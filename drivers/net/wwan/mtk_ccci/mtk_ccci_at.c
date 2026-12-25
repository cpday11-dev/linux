// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CCCI WWAN AT control ports (CCIF0 Q5 ch=10 RX / ch=12 TX).
 *
 * Brings up 3GPP TS 27.010 Basic-mode CMUX once HS2 completes and the modem
 * reaches MTK_CCCI_STATE_READY, exposing per-SIM and per-eUICC Linux WWAN AT
 * character devices matching MT6789 MOLY's stock gsm0710muxd DLCI layout:
 *
 *   /dev/wwan0at0 -> DLCI  3  (SIM1 primary AT, pttycmd1)
 *   /dev/wwan0at1 -> DLCI  2  (SIM1 secondary/URC AT, pttynoti)
 *   /dev/wwan0at2 -> DLCI  8  (SIM2 primary AT, ptty2cmd1)
 *   /dev/wwan0at3 -> DLCI  7  (SIM2 secondary/URC AT, ptty2noti)
 *   /dev/wwan0at4 -> DLCI 26  (SIM1 ATCI / eUICC, atci1)
 *   /dev/wwan0at5 -> DLCI 27  (SIM2 ATCI / eUICC, atci2)
 *
 * Falls back cleanly to a single raw /dev/wwan0at0 AT port if CMUX bring-up
 * fails on a non-CMUX firmware image.
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/ratelimit.h>
#include <linux/sched/signal.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wwan.h>

#include <linux/soc/mediatek/mtk_ccci.h>
#include "mtk_ccci_wwan.h"

#define MTK_CCCI_AT_TX_RETRIES		250

/* 3GPP TS 27.010 Basic-mode CMUX constants */
#define MTK_CMUX_FLAG			0xf9U
#define MTK_CMUX_CTRL_SABM		0x2fU
#define MTK_CMUX_CTRL_UA		0x63U
#define MTK_CMUX_CTRL_DM		0x0fU
#define MTK_CMUX_CTRL_DISC		0x43U
#define MTK_CMUX_CTRL_UIH		0xefU
#define MTK_CMUX_CTRL_UI		0x03U
#define MTK_CMUX_PF_BIT			0x10U

#define MTK_CMUX_N1			512U
#define MTK_CMUX_MAX_DLCI		64U
#define MTK_CMUX_MAX_RX_INFO		2048U
#define MTK_CMUX_INIT_BUF_SZ		1024U
#define MTK_CMUX_NUM_PORTS		6U
#define MTK_CMUX_MAX_CTRL_REPLIES	4U

static const u8 mtk_cmux_dlcis[MTK_CMUX_NUM_PORTS] = {
	3,	/* wwan0at0: SIM1 primary AT */
	2,	/* wwan0at1: SIM1 secondary / URC AT */
	8,	/* wwan0at2: SIM2 primary AT */
	7,	/* wwan0at3: SIM2 secondary / URC AT */
	26,	/* wwan0at4: SIM1 ATCI / eUICC */
	27,	/* wwan0at5: SIM2 ATCI / eUICC */
};

enum mtk_cmux_state {
	MTK_CMUX_STATE_DISABLED = 0,
	MTK_CMUX_STATE_AT_INIT,
	MTK_CMUX_STATE_MUX,
};

enum mtk_cmux_rx_phase {
	MTK_CMUX_RX_WAIT_SOF = 0,
	MTK_CMUX_RX_ADDR,
	MTK_CMUX_RX_CTRL,
	MTK_CMUX_RX_LEN1,
	MTK_CMUX_RX_LEN2,
	MTK_CMUX_RX_DATA,
	MTK_CMUX_RX_FCS,
	MTK_CMUX_RX_EOF,
};

struct mtk_cmux_ctrl_reply {
	u8 data[32];
	u8 len;
};

struct mtk_ccci_cmux_port {
	struct mtk_ccci_dev *ccci;
	struct wwan_port *port;
	u8 dlci;
	u8 idx;
	bool open;
};

struct mtk_ccci_cmux {
	enum mtk_cmux_state state;

	/* Pre-CMUX AT command handshake buffer (guarded by ccci->at_lock) */
	char init_buf[MTK_CMUX_INIT_BUF_SZ];
	size_t init_len;
	struct completion init_comp;

	/* DLCI control frame handshake state (guarded by ccci->at_lock) */
	u64 dlci_open_mask;
	u64 dlci_dm_mask;
	struct completion ctrl_comp;

	/* Byte-level TS 27.010 Basic-mode RX parser (guarded by ccci->at_lock) */
	enum mtk_cmux_rx_phase rx_phase;
	u8 rx_hdr[4];
	u8 rx_hdr_len;
	u8 rx_addr;
	u8 rx_ctrl;
	u8 rx_fcs;
	u32 rx_info_len;
	u32 rx_info_pos;
	u8 rx_info[MTK_CMUX_MAX_RX_INFO];

	struct mtk_ccci_cmux_port ports[MTK_CMUX_NUM_PORTS];
	struct mtk_ccci_cmux_port *dlci_map[MTK_CMUX_MAX_DLCI];
};

static u8 mtk_cmux_fcs_update(u8 fcs, const u8 *data, size_t len)
{
	size_t i;
	int bit;

	for (i = 0; i < len; i++) {
		fcs ^= data[i];
		for (bit = 0; bit < 8; bit++) {
			if (fcs & 1)
				fcs = (fcs >> 1) ^ 0xe0U;
			else
				fcs >>= 1;
		}
	}
	return fcs;
}

static u8 mtk_cmux_fcs(const u8 *data, size_t len)
{
	return 0xffU - mtk_cmux_fcs_update(0xffU, data, len);
}

static int mtk_ccci_at_send_pkt(struct mtk_ccci_dev *ccci, void *pkt,
				u32 pkt_len, bool blocking)
{
	struct mtk_ccci_header *hdr = pkt;
	int ret, tries;

	hdr->data[0] = 0;
	hdr->data[1] = pkt_len;
	hdr->channel = CCCI_CH_UART2_TX;
	hdr->seq_assert = 0;
	hdr->reserved = 0;

	for (tries = 0; tries < MTK_CCCI_AT_TX_RETRIES; tries++) {
		if (READ_ONCE(ccci->state) != MTK_CCCI_STATE_READY)
			return -ENODEV;

		ret = mtk_ccci_tx_send(ccci, MTK_CCIF_AT_QUEUE, pkt, pkt_len);
		if (ret != -ENOSPC) {
			if (!ret)
				atomic_inc(&ccci->at_tx_count);
			return ret;
		}
		if (!blocking)
			return -EAGAIN;
		if (signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(1000, 2000);
	}

	return -EAGAIN;
}

static int mtk_ccci_at_send_raw(struct mtk_ccci_dev *ccci, const u8 *data,
				size_t len, bool blocking)
{
	u32 pkt_len;
	u8 *pkt;
	int ret;

	if (!len)
		return 0;
	if (len > MTK_CCCI_AT_MTU)
		return -EINVAL;

	pkt_len = sizeof(struct mtk_ccci_header) + (u32)len;
	pkt = kmalloc(pkt_len, blocking ? GFP_KERNEL : GFP_ATOMIC);
	if (!pkt)
		return -ENOMEM;

	memcpy(pkt + sizeof(struct mtk_ccci_header), data, len);
	ret = mtk_ccci_at_send_pkt(ccci, pkt, pkt_len, blocking);
	kfree(pkt);
	return ret;
}

static int mtk_cmux_send_frame(struct mtk_ccci_dev *ccci, u8 dlci, u8 ctrl,
			       bool cr, const u8 *info, size_t info_len,
			       bool blocking)
{
	size_t frame_len, pos = sizeof(struct mtk_ccci_header);
	size_t hdr_start, hdr_len;
	u8 *pkt;
	u8 fcs;
	int ret;

	if (dlci >= MTK_CMUX_MAX_DLCI || info_len > MTK_CMUX_N1)
		return -EINVAL;

	hdr_len = (info_len <= 127U) ? 3U : 4U;
	frame_len = 1U + hdr_len + info_len + 2U; /* SOF + hdr + info + FCS + EOF */

	pkt = kmalloc(sizeof(struct mtk_ccci_header) + frame_len,
		      blocking ? GFP_KERNEL : GFP_ATOMIC);
	if (!pkt)
		return -ENOMEM;

	pkt[pos++] = MTK_CMUX_FLAG;
	hdr_start = pos;
	pkt[pos++] = (u8)((dlci << 2) | (cr ? 0x02U : 0x00U) | 0x01U);
	pkt[pos++] = ctrl;
	if (info_len <= 127U) {
		pkt[pos++] = (u8)((info_len << 1) | 0x01U);
	} else {
		pkt[pos++] = (u8)((info_len & 0x7fU) << 1);
		pkt[pos++] = (u8)(info_len >> 7);
	}

	fcs = mtk_cmux_fcs(pkt + hdr_start, hdr_len);
	if (info && info_len) {
		memcpy(pkt + pos, info, info_len);
		pos += info_len;
	}
	pkt[pos++] = fcs;
	pkt[pos++] = MTK_CMUX_FLAG;

	ret = mtk_ccci_at_send_pkt(ccci, pkt, (u32)pos, blocking);
	kfree(pkt);
	return ret;
}

static int mtk_cmux_send_uih(struct mtk_ccci_dev *ccci, u8 dlci,
			     const u8 *data, size_t len, bool blocking)
{
	int ret;

	while (len > 0) {
		size_t chunk = min_t(size_t, len, MTK_CMUX_N1);

		ret = mtk_cmux_send_frame(ccci, dlci, MTK_CMUX_CTRL_UIH, true,
					  data, chunk, blocking);
		if (ret)
			return ret;
		data += chunk;
		len -= chunk;
	}

	return 0;
}

/* Legacy single raw AT port ops (used only as fallback if CMUX fails) */
static int mtk_ccci_at_raw_start(struct wwan_port *port)
{
	struct mtk_ccci_dev *ccci = wwan_port_get_drvdata(port);
	unsigned long flags;

	if (READ_ONCE(ccci->state) != MTK_CCCI_STATE_READY)
		return -ENODEV;

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->at_open = true;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	return 0;
}

static void mtk_ccci_at_raw_stop(struct wwan_port *port)
{
	struct mtk_ccci_dev *ccci = wwan_port_get_drvdata(port);
	unsigned long flags;

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->at_open = false;
	spin_unlock_irqrestore(&ccci->at_lock, flags);
}

static int mtk_ccci_at_raw_send_seg(struct mtk_ccci_dev *ccci,
				    struct sk_buff *seg, bool blocking)
{
	u32 payload_len = skb_headlen(seg);

	if (!payload_len)
		return 0;
	if (skb_headroom(seg) < sizeof(struct mtk_ccci_header))
		return -EINVAL;

	skb_push(seg, sizeof(struct mtk_ccci_header));
	return mtk_ccci_at_send_pkt(ccci, seg->data,
				    payload_len + sizeof(struct mtk_ccci_header),
				    blocking);
}

static int mtk_ccci_at_raw_tx_common(struct wwan_port *port,
				     struct sk_buff *skb, bool blocking)
{
	struct mtk_ccci_dev *ccci = wwan_port_get_drvdata(port);
	struct sk_buff *cur = skb;
	int ret;

	while (cur) {
		ret = mtk_ccci_at_raw_send_seg(ccci, cur, blocking);
		if (ret)
			return ret;
		cur = (cur == skb) ? skb_shinfo(skb)->frag_list : cur->next;
	}

	consume_skb(skb);
	return 0;
}

static int mtk_ccci_at_raw_tx(struct wwan_port *port, struct sk_buff *skb)
{
	return mtk_ccci_at_raw_tx_common(port, skb, false);
}

static int mtk_ccci_at_raw_tx_blocking(struct wwan_port *port,
				       struct sk_buff *skb)
{
	return mtk_ccci_at_raw_tx_common(port, skb, true);
}

static const struct wwan_port_ops mtk_ccci_at_raw_ops = {
	.start = mtk_ccci_at_raw_start,
	.stop = mtk_ccci_at_raw_stop,
	.tx = mtk_ccci_at_raw_tx,
	.tx_blocking = mtk_ccci_at_raw_tx_blocking,
};

/* CMUX multi-DLCI WWAN AT port ops */
static int mtk_cmux_port_start(struct wwan_port *port)
{
	struct mtk_ccci_cmux_port *p = wwan_port_get_drvdata(port);
	struct mtk_ccci_dev *ccci = p->ccci;
	unsigned long flags;

	if (READ_ONCE(ccci->state) != MTK_CCCI_STATE_READY)
		return -ENODEV;

	spin_lock_irqsave(&ccci->at_lock, flags);
	p->open = true;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	return 0;
}

static void mtk_cmux_port_stop(struct wwan_port *port)
{
	struct mtk_ccci_cmux_port *p = wwan_port_get_drvdata(port);
	struct mtk_ccci_dev *ccci = p->ccci;
	unsigned long flags;

	spin_lock_irqsave(&ccci->at_lock, flags);
	p->open = false;
	spin_unlock_irqrestore(&ccci->at_lock, flags);
}

static int mtk_cmux_port_tx_common(struct wwan_port *port, struct sk_buff *skb,
				   bool blocking)
{
	struct mtk_ccci_cmux_port *p = wwan_port_get_drvdata(port);
	struct sk_buff *cur = skb;
	int ret;

	while (cur) {
		if (skb_headlen(cur)) {
			ret = mtk_cmux_send_uih(p->ccci, p->dlci, cur->data,
						skb_headlen(cur), blocking);
			if (ret)
				return ret;
		}
		cur = (cur == skb) ? skb_shinfo(skb)->frag_list : cur->next;
	}

	consume_skb(skb);
	return 0;
}

static int mtk_cmux_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	return mtk_cmux_port_tx_common(port, skb, false);
}

static int mtk_cmux_port_tx_blocking(struct wwan_port *port,
				     struct sk_buff *skb)
{
	return mtk_cmux_port_tx_common(port, skb, true);
}

static const struct wwan_port_ops mtk_cmux_port_ops = {
	.start = mtk_cmux_port_start,
	.stop = mtk_cmux_port_stop,
	.tx = mtk_cmux_port_tx,
	.tx_blocking = mtk_cmux_port_tx_blocking,
};

static void mtk_ccci_at_log_urc(struct mtk_ccci_dev *ccci, int dlci,
				const u8 *payload, u32 payload_len)
{
	char preview[80];
	u32 i, out = 0;

	if (!__ratelimit(&ccci->at_urc_rs))
		return;

	for (i = 0; i < payload_len && out + 1 < sizeof(preview); i++) {
		unsigned char c = payload[i];

		if (c == '\r' || c == '\n') {
			if (out > 0 && preview[out - 1] != ' ')
				preview[out++] = ' ';
		} else if (isprint(c)) {
			preview[out++] = c;
		} else {
			preview[out++] = '.';
		}
	}
	while (out > 0 && preview[out - 1] == ' ')
		out--;
	preview[out] = '\0';

	if (dlci >= 0)
		dev_dbg(ccci->dev, "AT RX dlci=%d (%u B, port closed): %s\n",
			dlci, payload_len, preview);
	else
		dev_dbg(ccci->dev, "AT RX (%u B, port closed): %s\n",
			payload_len, preview);
}

static void mtk_cmux_handle_dlci0_locked(const u8 *info, u32 info_len,
					 struct mtk_cmux_ctrl_reply *replies,
					 u32 *n_replies)
{
	u32 pos = 0;

	while (pos + 2 <= info_len) {
		u8 type = info[pos++];
		u8 lb = info[pos++];
		u32 vlen;
		bool two_byte_len = false;

		if (lb & 0x01U) {
			vlen = lb >> 1;
		} else {
			if (pos >= info_len)
				break;
			vlen = (lb >> 1) | ((u32)info[pos++] << 7);
			two_byte_len = true;
		}

		if (pos + vlen > info_len)
			break;

		/* Reply to MD->AP CMUX control commands (MSC, TEST, FC, PSC, PN) */
		if ((type & 0x02U) && !two_byte_len &&
		    *n_replies < MTK_CMUX_MAX_CTRL_REPLIES && vlen <= 28U) {
			struct mtk_cmux_ctrl_reply *r = &replies[(*n_replies)++];

			r->data[0] = type & ~0x02U;
			r->data[1] = lb;
			if (vlen)
				memcpy(&r->data[2], &info[pos], vlen);
			r->len = (u8)(2U + vlen);
		}

		pos += vlen;
	}
}

static void mtk_cmux_dispatch_frame_locked(struct mtk_ccci_dev *ccci,
					   struct mtk_ccci_cmux *cmux,
					   struct mtk_cmux_ctrl_reply *replies,
					   u32 *n_replies)
{
	u8 dlci = cmux->rx_addr >> 2;
	u8 ctrl_base = cmux->rx_ctrl & ~MTK_CMUX_PF_BIT;
	u8 expected_fcs;

	if (ctrl_base == MTK_CMUX_CTRL_UI) {
		u8 f = mtk_cmux_fcs_update(0xffU, cmux->rx_hdr,
					   cmux->rx_hdr_len);
		f = mtk_cmux_fcs_update(f, cmux->rx_info, cmux->rx_info_len);
		expected_fcs = 0xffU - f;
	} else {
		expected_fcs = mtk_cmux_fcs(cmux->rx_hdr, cmux->rx_hdr_len);
	}

	if (expected_fcs != cmux->rx_fcs) {
		if (__ratelimit(&ccci->at_urc_rs))
			dev_warn(ccci->dev,
				 "CMUX bad FCS on dlci=%u ctrl=0x%02x len=%u (got 0x%02x want 0x%02x)\n",
				 dlci, cmux->rx_ctrl, cmux->rx_info_len,
				 cmux->rx_fcs, expected_fcs);
		return;
	}

	if (ctrl_base == MTK_CMUX_CTRL_UA) {
		if (dlci < MTK_CMUX_MAX_DLCI) {
			cmux->dlci_open_mask |= BIT_ULL(dlci);
			complete(&cmux->ctrl_comp);
		}
		return;
	}

	if (ctrl_base == MTK_CMUX_CTRL_DM) {
		if (dlci < MTK_CMUX_MAX_DLCI) {
			cmux->dlci_dm_mask |= BIT_ULL(dlci);
			complete(&cmux->ctrl_comp);
		}
		return;
	}

	if (ctrl_base != MTK_CMUX_CTRL_UIH && ctrl_base != MTK_CMUX_CTRL_UI)
		return;

	if (!cmux->rx_info_len)
		return;

	if (dlci == 0) {
		mtk_cmux_handle_dlci0_locked(cmux->rx_info, cmux->rx_info_len,
					     replies, n_replies);
		return;
	}

	if (dlci < MTK_CMUX_MAX_DLCI && cmux->dlci_map[dlci]) {
		struct mtk_ccci_cmux_port *p = cmux->dlci_map[dlci];

		if (p->port && p->open) {
			struct sk_buff *skb = alloc_skb(cmux->rx_info_len,
							GFP_ATOMIC);
			if (skb) {
				skb_put_data(skb, cmux->rx_info,
					     cmux->rx_info_len);
				wwan_port_rx(p->port, skb);
			}
			return;
		}
	}

	mtk_ccci_at_log_urc(ccci, dlci, cmux->rx_info, cmux->rx_info_len);
}

static void mtk_cmux_rx_byte_locked(struct mtk_ccci_dev *ccci,
				    struct mtk_ccci_cmux *cmux, u8 b,
				    struct mtk_cmux_ctrl_reply *replies,
				    u32 *n_replies)
{
	switch (cmux->rx_phase) {
	case MTK_CMUX_RX_WAIT_SOF:
		if (b == MTK_CMUX_FLAG)
			cmux->rx_phase = MTK_CMUX_RX_ADDR;
		break;

	case MTK_CMUX_RX_ADDR:
		if (b == MTK_CMUX_FLAG)
			break;
		cmux->rx_hdr[0] = b;
		cmux->rx_addr = b;
		cmux->rx_phase = MTK_CMUX_RX_CTRL;
		break;

	case MTK_CMUX_RX_CTRL:
		cmux->rx_hdr[1] = b;
		cmux->rx_ctrl = b;
		cmux->rx_phase = MTK_CMUX_RX_LEN1;
		break;

	case MTK_CMUX_RX_LEN1:
		cmux->rx_hdr[2] = b;
		if (b & 0x01U) {
			cmux->rx_hdr_len = 3;
			cmux->rx_info_len = b >> 1;
			cmux->rx_info_pos = 0;
			cmux->rx_phase = cmux->rx_info_len ?
					 MTK_CMUX_RX_DATA : MTK_CMUX_RX_FCS;
		} else {
			cmux->rx_phase = MTK_CMUX_RX_LEN2;
		}
		break;

	case MTK_CMUX_RX_LEN2:
		cmux->rx_hdr[3] = b;
		cmux->rx_hdr_len = 4;
		cmux->rx_info_len = (cmux->rx_hdr[2] >> 1) | ((u32)b << 7);
		cmux->rx_info_pos = 0;
		if (cmux->rx_info_len > MTK_CMUX_MAX_RX_INFO) {
			cmux->rx_phase = MTK_CMUX_RX_WAIT_SOF;
		} else {
			cmux->rx_phase = cmux->rx_info_len ?
					 MTK_CMUX_RX_DATA : MTK_CMUX_RX_FCS;
		}
		break;

	case MTK_CMUX_RX_DATA:
		cmux->rx_info[cmux->rx_info_pos++] = b;
		if (cmux->rx_info_pos >= cmux->rx_info_len)
			cmux->rx_phase = MTK_CMUX_RX_FCS;
		break;

	case MTK_CMUX_RX_FCS:
		cmux->rx_fcs = b;
		cmux->rx_phase = MTK_CMUX_RX_EOF;
		break;

	case MTK_CMUX_RX_EOF:
		if (b == MTK_CMUX_FLAG) {
			mtk_cmux_dispatch_frame_locked(ccci, cmux,
						       replies, n_replies);
			/* Stay ready for either shared or separate next SOF */
			cmux->rx_phase = MTK_CMUX_RX_ADDR;
		} else {
			cmux->rx_phase = MTK_CMUX_RX_WAIT_SOF;
		}
		break;
	}
}

void mtk_ccci_at_rx(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len)
{
	struct mtk_cmux_ctrl_reply replies[MTK_CMUX_MAX_CTRL_REPLIES];
	struct mtk_ccci_cmux *cmux;
	const u8 *payload;
	u32 payload_len, i, n_replies = 0;
	unsigned long flags;
	bool delivered = false;

	if (len <= sizeof(struct mtk_ccci_header))
		return;

	payload = pkt + sizeof(struct mtk_ccci_header);
	payload_len = len - sizeof(struct mtk_ccci_header);
	atomic_inc(&ccci->at_rx_count);

	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux = ccci->cmux;
	if (cmux) {
		if (cmux->state == MTK_CMUX_STATE_AT_INIT) {
			size_t avail, copy_len;

			if (cmux->init_len >= MTK_CMUX_INIT_BUF_SZ - 1U) {
				size_t keep = MTK_CMUX_INIT_BUF_SZ / 2U;

				memmove(cmux->init_buf,
					cmux->init_buf + cmux->init_len - keep,
					keep);
				cmux->init_len = keep;
			}
			avail = MTK_CMUX_INIT_BUF_SZ - 1U - cmux->init_len;
			copy_len = min_t(size_t, payload_len, avail);
			if (copy_len) {
				memcpy(cmux->init_buf + cmux->init_len,
				       payload, copy_len);
				cmux->init_len += copy_len;
				cmux->init_buf[cmux->init_len] = '\0';
				complete(&cmux->init_comp);
			}
		} else if (cmux->state == MTK_CMUX_STATE_MUX) {
			for (i = 0; i < payload_len; i++)
				mtk_cmux_rx_byte_locked(ccci, cmux, payload[i],
							replies, &n_replies);
		}
		spin_unlock_irqrestore(&ccci->at_lock, flags);

		for (i = 0; i < n_replies; i++)
			mtk_cmux_send_frame(ccci, 0, MTK_CMUX_CTRL_UIH, true,
					    replies[i].data, replies[i].len,
					    false);
		return;
	}

	if (ccci->at_port && ccci->at_open) {
		struct sk_buff *skb = alloc_skb(payload_len, GFP_ATOMIC);

		if (skb) {
			skb_put_data(skb, payload, payload_len);
			wwan_port_rx(ccci->at_port, skb);
			delivered = true;
		}
	}
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	if (!delivered)
		mtk_ccci_at_log_urc(ccci, -1, payload, payload_len);
}

static void mtk_cmux_init_clear(struct mtk_ccci_dev *ccci,
				struct mtk_ccci_cmux *cmux)
{
	unsigned long flags;

	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux->init_len = 0;
	cmux->init_buf[0] = '\0';
	reinit_completion(&cmux->init_comp);
	spin_unlock_irqrestore(&ccci->at_lock, flags);
}

static bool mtk_cmux_init_has_ok(const char *buf, size_t len)
{
	return strstr(buf, "\r\nOK\r\n") ||
	       (len >= 4U && !memcmp(buf, "OK\r\n", 4U)) ||
	       strstr(buf, "\nOK\r\n");
}

static bool mtk_cmux_init_wait(struct mtk_ccci_dev *ccci,
			       struct mtk_ccci_cmux *cmux,
			       const char *extra_token,
			       unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	unsigned long flags;

	for (;;) {
		bool matched;
		long rem;

		spin_lock_irqsave(&ccci->at_lock, flags);
		matched = mtk_cmux_init_has_ok(cmux->init_buf, cmux->init_len) ||
			  (extra_token && strstr(cmux->init_buf, extra_token));
		if (!matched)
			reinit_completion(&cmux->init_comp);
		spin_unlock_irqrestore(&ccci->at_lock, flags);

		if (matched)
			return true;

		rem = (long)(deadline - jiffies);
		if (rem <= 0)
			return false;

		wait_for_completion_timeout(&cmux->init_comp, (unsigned long)rem);
	}
}

static int mtk_cmux_open_dlci(struct mtk_ccci_dev *ccci,
			      struct mtk_ccci_cmux *cmux, u8 dlci,
			      int max_tries)
{
	unsigned long flags;
	int attempt, ret;

	for (attempt = 0; attempt < max_tries; attempt++) {
		unsigned long deadline = jiffies + msecs_to_jiffies(400);

		spin_lock_irqsave(&ccci->at_lock, flags);
		cmux->dlci_open_mask &= ~BIT_ULL(dlci);
		cmux->dlci_dm_mask &= ~BIT_ULL(dlci);
		reinit_completion(&cmux->ctrl_comp);
		spin_unlock_irqrestore(&ccci->at_lock, flags);

		ret = mtk_cmux_send_frame(ccci, dlci,
					  MTK_CMUX_CTRL_SABM | MTK_CMUX_PF_BIT,
					  true, NULL, 0, true);
		if (ret)
			return ret;

		for (;;) {
			bool opened, rejected;
			long rem;

			spin_lock_irqsave(&ccci->at_lock, flags);
			opened = !!(cmux->dlci_open_mask & BIT_ULL(dlci));
			rejected = !!(cmux->dlci_dm_mask & BIT_ULL(dlci));
			if (!opened && !rejected)
				reinit_completion(&cmux->ctrl_comp);
			spin_unlock_irqrestore(&ccci->at_lock, flags);

			if (opened)
				return 0;
			if (rejected)
				break;

			rem = (long)(deadline - jiffies);
			if (rem <= 0)
				break;

			wait_for_completion_timeout(&cmux->ctrl_comp,
						    (unsigned long)rem);
		}
		msleep(50);
	}

	return -ETIMEDOUT;
}

static int mtk_cmux_setup(struct mtk_ccci_dev *ccci)
{
	static const char cmd_at[] = "AT\r\n";
	static const char cmd_ate0[] = "ATE0\r\n";
	static const char cmd_cmux[] = "AT+CMUX=0,0,5,512\r\n";
	struct wwan_port_caps caps = {
		.frag_len = MTK_CMUX_N1,
		.headroom_len = 0,
	};
	struct mtk_ccci_cmux *cmux;
	unsigned long flags;
	bool ready = false;
	int i, ret;

	cmux = kzalloc(sizeof(*cmux), GFP_KERNEL);
	if (!cmux)
		return -ENOMEM;

	init_completion(&cmux->init_comp);
	init_completion(&cmux->ctrl_comp);
	cmux->state = MTK_CMUX_STATE_AT_INIT;

	for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
		u8 dlci = mtk_cmux_dlcis[i];

		cmux->ports[i].ccci = ccci;
		cmux->ports[i].dlci = dlci;
		cmux->ports[i].idx = (u8)i;
		cmux->dlci_map[dlci] = &cmux->ports[i];
	}

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->cmux = cmux;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	/* Wait for MOLY UART2 AT parser to come online after HS2 */
	for (i = 0; i < 20; i++) {
		mtk_cmux_init_clear(ccci, cmux);
		ret = mtk_ccci_at_send_raw(ccci, cmd_at, sizeof(cmd_at) - 1,
					   true);
		if (ret)
			goto err_teardown;
		if (mtk_cmux_init_wait(ccci, cmux, NULL, 250)) {
			ready = true;
			break;
		}
	}
	if (!ready) {
		dev_warn(ccci->dev, "CMUX init: modem did not answer AT\n");
		ret = -ETIMEDOUT;
		goto err_teardown;
	}

	mtk_cmux_init_clear(ccci, cmux);
	ret = mtk_ccci_at_send_raw(ccci, cmd_ate0, sizeof(cmd_ate0) - 1, true);
	if (ret)
		goto err_teardown;
	mtk_cmux_init_wait(ccci, cmux, NULL, 1000);

	mtk_cmux_init_clear(ccci, cmux);
	ret = mtk_ccci_at_send_raw(ccci, cmd_cmux, sizeof(cmd_cmux) - 1, true);
	if (ret)
		goto err_teardown;
	if (!mtk_cmux_init_wait(ccci, cmux, "+CMUX: READY", 2000)) {
		dev_warn(ccci->dev, "CMUX init: AT+CMUX=0,0,5,512 timed out\n");
		ret = -ETIMEDOUT;
		goto err_teardown;
	}

	/* Allow trailing OK and MOLY UART2 mode switch to settle */
	msleep(80);

	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux->rx_phase = MTK_CMUX_RX_WAIT_SOF;
	cmux->state = MTK_CMUX_STATE_MUX;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	ret = mtk_cmux_open_dlci(ccci, cmux, 0, 5);
	if (ret) {
		dev_warn(ccci->dev, "CMUX init: SABM DLCI 0 failed (%d)\n", ret);
		goto err_teardown;
	}

	for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
		u8 dlci = mtk_cmux_dlcis[i];

		ret = mtk_cmux_open_dlci(ccci, cmux, dlci, 3);
		if (ret) {
			dev_warn(ccci->dev,
				 "CMUX init: SABM DLCI %u failed (%d)\n",
				 dlci, ret);
			goto err_teardown;
		}
	}

	for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
		struct wwan_port *port;

		port = wwan_create_port(ccci->dev, WWAN_PORT_AT,
					&mtk_cmux_port_ops, &caps,
					&cmux->ports[i]);
		if (IS_ERR(port)) {
			ret = PTR_ERR(port);
			dev_err(ccci->dev,
				"CMUX failed to create AT port %d (DLCI %u): %d\n",
				i, mtk_cmux_dlcis[i], ret);
			goto err_remove_ports;
		}
		spin_lock_irqsave(&ccci->at_lock, flags);
		cmux->ports[i].port = port;
		spin_unlock_irqrestore(&ccci->at_lock, flags);
	}

	dev_info(ccci->dev,
		 "TS 27.010 CMUX active: %u AT ports (DLCIs 3,2,8,7,26,27)\n",
		 MTK_CMUX_NUM_PORTS);
	return 0;

err_remove_ports:
	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux->state = MTK_CMUX_STATE_DISABLED;
	ccci->cmux = NULL;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
		if (cmux->ports[i].port) {
			wwan_remove_port(cmux->ports[i].port);
			cmux->ports[i].port = NULL;
		}
	}
	kfree(cmux);
	return ret;

err_teardown:
	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux->state = MTK_CMUX_STATE_DISABLED;
	ccci->cmux = NULL;
	spin_unlock_irqrestore(&ccci->at_lock, flags);
	kfree(cmux);
	return ret;
}

int mtk_ccci_at_register(struct mtk_ccci_dev *ccci)
{
	struct wwan_port_caps caps = {
		.frag_len = MTK_CCCI_AT_MTU,
		.headroom_len = sizeof(struct mtk_ccci_header),
	};
	struct wwan_port *port;
	unsigned long flags;
	int ret;

	ret = mtk_cmux_setup(ccci);
	if (!ret)
		return 0;

	dev_warn(ccci->dev,
		 "CMUX bring-up failed (%d); falling back to single raw AT port\n",
		 ret);

	port = wwan_create_port(ccci->dev, WWAN_PORT_AT, &mtk_ccci_at_raw_ops,
				&caps, ccci);
	if (IS_ERR(port)) {
		dev_err(ccci->dev, "failed to create WWAN AT port: %ld\n",
			PTR_ERR(port));
		return PTR_ERR(port);
	}

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->at_port = port;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	dev_dbg(ccci->dev, "registered fallback WWAN AT port (CCIF Q%u ch %u/%u)\n",
		MTK_CCIF_AT_QUEUE, CCCI_CH_UART2_RX, CCCI_CH_UART2_TX);
	return 0;
}

void mtk_ccci_at_unregister(struct mtk_ccci_dev *ccci)
{
	struct wwan_port *cmux_ports[MTK_CMUX_NUM_PORTS] = {};
	struct mtk_ccci_cmux *cmux;
	struct wwan_port *port;
	unsigned long flags;
	int i;

	spin_lock_irqsave(&ccci->at_lock, flags);
	cmux = ccci->cmux;
	ccci->cmux = NULL;
	if (cmux) {
		cmux->state = MTK_CMUX_STATE_DISABLED;
		for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
			cmux_ports[i] = cmux->ports[i].port;
			cmux->ports[i].port = NULL;
			cmux->ports[i].open = false;
		}
	}
	port = ccci->at_port;
	ccci->at_port = NULL;
	ccci->at_open = false;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	for (i = 0; i < MTK_CMUX_NUM_PORTS; i++) {
		if (cmux_ports[i])
			wwan_remove_port(cmux_ports[i]);
	}
	kfree(cmux);

	if (port)
		wwan_remove_port(port);
}
