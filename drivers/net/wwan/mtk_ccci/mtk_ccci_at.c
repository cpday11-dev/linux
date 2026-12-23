// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CCCI WWAN AT control port (CCIF0 Q5 ch=10 RX / ch=12 TX).
 *
 * Exposes the modem's UART2 AT command channel as a standard Linux WWAN AT
 * character device (/dev/wwan0at0) once HS2 completes and the modem reaches
 * MTK_CCCI_STATE_READY.
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/atomic.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/minmax.h>
#include <linux/ratelimit.h>
#include <linux/sched/signal.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/wwan.h>

#include <linux/soc/mediatek/mtk_ccci.h>
#include "mtk_ccci_wwan.h"

#define MTK_CCCI_AT_TX_RETRIES	250

static int mtk_ccci_at_start(struct wwan_port *port)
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

static void mtk_ccci_at_stop(struct wwan_port *port)
{
	struct mtk_ccci_dev *ccci = wwan_port_get_drvdata(port);
	unsigned long flags;

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->at_open = false;
	spin_unlock_irqrestore(&ccci->at_lock, flags);
}

static int mtk_ccci_at_send_seg(struct mtk_ccci_dev *ccci, struct sk_buff *seg,
				bool blocking)
{
	struct mtk_ccci_header *hdr;
	u32 payload_len = skb_headlen(seg);
	u32 pkt_len;
	int ret, tries;

	if (!payload_len)
		return 0;
	if (skb_headroom(seg) < sizeof(*hdr))
		return -EINVAL;

	hdr = skb_push(seg, sizeof(*hdr));
	pkt_len = payload_len + sizeof(*hdr);
	hdr->data[0] = 0;
	hdr->data[1] = pkt_len;
	hdr->channel = CCCI_CH_UART2_TX;
	hdr->seq_assert = 0;
	hdr->reserved = 0;

	for (tries = 0; tries < MTK_CCCI_AT_TX_RETRIES; tries++) {
		if (READ_ONCE(ccci->state) != MTK_CCCI_STATE_READY)
			return -ENODEV;

		ret = mtk_ccci_tx_send(ccci, MTK_CCIF_AT_QUEUE, seg->data,
				       pkt_len);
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

static int mtk_ccci_at_tx_common(struct wwan_port *port, struct sk_buff *skb,
				 bool blocking)
{
	struct mtk_ccci_dev *ccci = wwan_port_get_drvdata(port);
	struct sk_buff *cur = skb;
	int ret;

	while (cur) {
		ret = mtk_ccci_at_send_seg(ccci, cur, blocking);
		if (ret)
			return ret;
		cur = (cur == skb) ? skb_shinfo(skb)->frag_list : cur->next;
	}

	consume_skb(skb);
	return 0;
}

static int mtk_ccci_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	return mtk_ccci_at_tx_common(port, skb, false);
}

static int mtk_ccci_at_tx_blocking(struct wwan_port *port, struct sk_buff *skb)
{
	return mtk_ccci_at_tx_common(port, skb, true);
}

static const struct wwan_port_ops mtk_ccci_at_ops = {
	.start = mtk_ccci_at_start,
	.stop = mtk_ccci_at_stop,
	.tx = mtk_ccci_at_tx,
	.tx_blocking = mtk_ccci_at_tx_blocking,
};

static void mtk_ccci_at_log_urc(struct mtk_ccci_dev *ccci, const u8 *payload,
				u32 payload_len)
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

	dev_dbg(ccci->dev, "AT RX (%u B, port closed): %s\n",
		payload_len, preview);
}

void mtk_ccci_at_rx(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len)
{
	const u8 *payload;
	u32 payload_len;
	struct sk_buff *skb;
	unsigned long flags;
	bool delivered = false;

	if (len <= sizeof(struct mtk_ccci_header))
		return;

	payload = pkt + sizeof(struct mtk_ccci_header);
	payload_len = len - sizeof(struct mtk_ccci_header);
	atomic_inc(&ccci->at_rx_count);

	skb = alloc_skb(payload_len, GFP_KERNEL);
	if (!skb)
		return;
	skb_put_data(skb, payload, payload_len);

	spin_lock_irqsave(&ccci->at_lock, flags);
	if (ccci->at_port && ccci->at_open) {
		wwan_port_rx(ccci->at_port, skb);
		delivered = true;
	}
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	if (!delivered) {
		kfree_skb(skb);
		mtk_ccci_at_log_urc(ccci, payload, payload_len);
	}
}

int mtk_ccci_at_register(struct mtk_ccci_dev *ccci)
{
	struct wwan_port_caps caps = {
		.frag_len = MTK_CCCI_AT_MTU,
		.headroom_len = sizeof(struct mtk_ccci_header),
	};
	struct wwan_port *port;
	unsigned long flags;

	port = wwan_create_port(ccci->dev, WWAN_PORT_AT, &mtk_ccci_at_ops,
				&caps, ccci);
	if (IS_ERR(port)) {
		dev_err(ccci->dev, "failed to create WWAN AT port: %ld\n",
			PTR_ERR(port));
		return PTR_ERR(port);
	}

	spin_lock_irqsave(&ccci->at_lock, flags);
	ccci->at_port = port;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	dev_dbg(ccci->dev, "registered WWAN AT port (CCIF Q%u ch %u/%u)\n",
		MTK_CCIF_AT_QUEUE, CCCI_CH_UART2_RX, CCCI_CH_UART2_TX);
	return 0;
}

void mtk_ccci_at_unregister(struct mtk_ccci_dev *ccci)
{
	struct wwan_port *port;
	unsigned long flags;

	spin_lock_irqsave(&ccci->at_lock, flags);
	port = ccci->at_port;
	ccci->at_port = NULL;
	ccci->at_open = false;
	spin_unlock_irqrestore(&ccci->at_lock, flags);

	if (port)
		wwan_remove_port(port);
}
