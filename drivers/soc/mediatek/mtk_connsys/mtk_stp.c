// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS STP (Serial Transport Protocol) & PSM Engine
 *
 * Implements STP Mandatory Mode (0x08) for early WMT handshake and STP Full
 * Mode (0x04) with 7-frame sliding window, CRC-16/ARC payload integrity,
 * immediate 4-byte ACKs, 180 ms timeout retransmission with 0x7F resync,
 * and autonomous CONNSYS Power Saving Mode (PSM) over BTIF.
 */

#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mtk_connsys_internal.h"

static void mtk_stp_send_ack_locked(struct mtk_connsys_dev *connsys)
{
	struct mtk_stp_state *stp = &connsys->stp;
	u8 ack_pkt[4];

	ack_pkt[0] = 0x80 | (stp->txack & 0x07);
	ack_pkt[1] = 0x00;
	ack_pkt[2] = 0x00;
	ack_pkt[3] = ack_pkt[0];

	mtk_btif_write(connsys->btif, ack_pkt, sizeof(ack_pkt));
}

static void mtk_stp_process_rxack_locked(struct mtk_connsys_dev *connsys,
					 u8 ack)
{
	struct mtk_stp_state *stp = &connsys->stp;

	if (ack == stp->rxack)
		return;

	while (stp->rxack != ack && stp->winspace < MTK_STP_WINSIZE) {
		stp->rxack = (stp->rxack + 1) & 0x07;
		stp->winspace++;
	}

	stp->retry_count = 0;
	if (stp->winspace == MTK_STP_WINSIZE)
		timer_delete(&stp->tx_timer);
	else
		mod_timer(&stp->tx_timer,
			  jiffies + msecs_to_jiffies(MTK_STP_TX_TIMEOUT_MS));
}

static void mtk_stp_tx_timeout(struct timer_list *t)
{
	struct mtk_stp_state *stp = timer_container_of(stp, t, tx_timer);
	struct mtk_connsys_dev *connsys =
		container_of(stp, struct mtk_connsys_dev, stp);

	if (stp->mode == MTK_STP_MODE_FULL)
		queue_work(connsys->wq, &stp->retry_work);
}

static void mtk_stp_retry_work(struct work_struct *work)
{
	struct mtk_stp_state *stp =
		container_of(work, struct mtk_stp_state, retry_work);
	struct mtk_connsys_dev *connsys =
		container_of(stp, struct mtk_connsys_dev, stp);
	static const u8 resync[4] = { 0x7F, 0x7F, 0x7F, 0x7F };
	unsigned long flags;
	u8 seq, end_seq;
	bool trigger_reset = false;

	spin_lock_irqsave(&stp->lock, flags);
	if (stp->mode != MTK_STP_MODE_FULL || stp->winspace == MTK_STP_WINSIZE) {
		spin_unlock_irqrestore(&stp->lock, flags);
		return;
	}

	if (++stp->retry_count > MTK_STP_RETRY_LIMIT) {
		dev_err(connsys->dev,
			"STP TX retry limit exceeded (txseq=%u rxack=%u win=%u)\n",
			stp->txseq, stp->rxack, stp->winspace);
		stp->ready = false;
		trigger_reset = true;
		spin_unlock_irqrestore(&stp->lock, flags);
		if (trigger_reset)
			queue_work(connsys->wq, &stp->assert_work);
		return;
	}

	mtk_btif_write(connsys->btif, resync, sizeof(resync));

	seq = (stp->rxack + 1) & 0x07;
	end_seq = stp->txseq;
	while (seq != end_seq) {
		struct mtk_stp_tx_slot *slot = &stp->tx_slots[seq];

		slot->frame[0] = 0x80 | ((seq & 0x07) << 3) | (stp->txack & 0x07);
		slot->frame[3] = (slot->frame[0] + slot->frame[1] +
				  slot->frame[2]) & 0xFF;
		mtk_btif_write(connsys->btif, slot->frame, slot->len);
		seq = (seq + 1) & 0x07;
	}

	mod_timer(&stp->tx_timer,
		  jiffies + msecs_to_jiffies(MTK_STP_TX_TIMEOUT_MS));
	spin_unlock_irqrestore(&stp->lock, flags);
}

static void mtk_stp_assert_work(struct work_struct *work)
{
	struct mtk_stp_state *stp =
		container_of(work, struct mtk_stp_state, assert_work);
	struct mtk_connsys_dev *connsys =
		container_of(stp, struct mtk_connsys_dev, stp);

	dev_err(connsys->dev, "CONNSYS firmware assert / STP failure detected, scheduling reset\n");
	mtk_connsys_trigger_reset(connsys);
}

static void mtk_stp_dispatch_pkt(struct mtk_connsys_dev *connsys, u8 type,
				 const u8 *buf, size_t len)
{
	struct mtk_stp_state *stp = &connsys->stp;
	mtk_stp_rx_cb_t cb = NULL;
	void *ctx = NULL;
	unsigned long flags;

	if (type == MTK_STP_CH_STP) {
		if (len > 0) {
			dev_err(connsys->dev, "CONNSYS FW assert msg (%zuB): %.*s\n",
				len, (int)min_t(size_t, len, 128), buf);
			stp->ready = false;
			queue_work(connsys->wq, &stp->assert_work);
		}
		return;
	}

	/* Async COEX notifications (WMT opcode 0x16) are ignored cleanly */
	if (type == MTK_STP_CH_WMT && len >= 2 && buf[1] == 0x16)
		return;

	if (type >= MTK_STP_CH_MAX)
		return;

	spin_lock_irqsave(&stp->cb_lock, flags);
	cb = stp->rx_cb[type];
	ctx = stp->rx_ctx[type];
	spin_unlock_irqrestore(&stp->cb_lock, flags);

	if (cb)
		cb(ctx, buf, len);
}

static void mtk_stp_complete_frame(struct mtk_connsys_dev *connsys)
{
	struct mtk_stp_state *stp = &connsys->stp;
	u8 type = stp->pkt_type;
	u16 len = stp->pkt_len;
	bool deliver = false;
	unsigned long flags;

	if (stp->mode == MTK_STP_MODE_MANDATORY) {
		if (len <= sizeof(stp->deliver_buf)) {
			memcpy(stp->deliver_buf, stp->rx_buf, len);
			deliver = true;
		}
		if (deliver)
			mtk_stp_dispatch_pkt(connsys, type, stp->deliver_buf,
					     len);
		return;
	}

	/* Full mode: verify CRC-16/ARC over payload bytes only */
	if (len > 0) {
		u16 calc = crc16(0, stp->rx_buf, len);

		if (calc != stp->rx_crc) {
			dev_warn_ratelimited(connsys->dev,
					     "STP CRC mismatch (got 0x%04x exp 0x%04x len=%u)\n",
					     stp->rx_crc, calc, len);
			return;
		}
	}

	spin_lock_irqsave(&stp->lock, flags);
	mtk_stp_process_rxack_locked(connsys, stp->pkt_ack);

	if (len > 0) {
		if (stp->pkt_seq == stp->expected_rxseq) {
			stp->txack = stp->expected_rxseq;
			stp->expected_rxseq = (stp->expected_rxseq + 1) & 0x07;
			memcpy(stp->deliver_buf, stp->rx_buf, len);
			deliver = true;
		}
		mtk_stp_send_ack_locked(connsys);
	}
	spin_unlock_irqrestore(&stp->lock, flags);

	if (deliver) {
		if (stp->psm_enabled && stp->psm_state == MTK_PSM_ACT)
			mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
					 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
		mtk_stp_dispatch_pkt(connsys, type, stp->deliver_buf, len);
	}
}

void mtk_stp_rx_bytes(void *ctx, const u8 *buf, size_t len)
{
	struct mtk_connsys_dev *connsys = ctx;
	struct mtk_stp_state *stp = &connsys->stp;
	size_t i;

	if (stp->mode == MTK_STP_MODE_DISABLED)
		return;

	for (i = 0; i < len; i++) {
		u8 b = buf[i];

		switch (stp->parse_state) {
		case STP_PARSE_SYNC:
			if ((b & 0xC0) == 0x80) {
				stp->hdr[0] = b;
				stp->pkt_seq = (b >> 3) & 0x07;
				stp->pkt_ack = b & 0x07;
				stp->parse_state = STP_PARSE_ACK;
			} else if (b == 0x7F) {
				stp->parse_state = STP_PARSE_RESYNC2;
			}
			break;

		case STP_PARSE_ACK:
			stp->hdr[1] = b;
			stp->pkt_type = (b >> 4) & 0x07;
			stp->pkt_len = (u16)(b & 0x0F) << 8;
			stp->parse_state = STP_PARSE_LEN;
			break;

		case STP_PARSE_LEN:
			stp->hdr[2] = b;
			stp->pkt_len |= b;
			stp->parse_state = STP_PARSE_CSUM;
			break;

		case STP_PARSE_CSUM:
			stp->hdr[3] = b;
			if (stp->mode == MTK_STP_MODE_FULL) {
				u8 csum = (stp->hdr[0] + stp->hdr[1] +
					   stp->hdr[2]) & 0xFF;

				if (b != csum || stp->pkt_len > MTK_STP_MAX_PKT_LEN) {
					dev_warn_ratelimited(connsys->dev,
							     "STP header csum/len error (%02x %02x %02x %02x)\n",
							     stp->hdr[0], stp->hdr[1],
							     stp->hdr[2], stp->hdr[3]);
					stp->parse_state = STP_PARSE_RESYNC1;
					break;
				}
			} else if (stp->pkt_len > MTK_STP_MAX_PKT_LEN) {
				stp->parse_state = STP_PARSE_SYNC;
				break;
			}

			if (stp->pkt_len == 0) {
				stp->parse_state = STP_PARSE_SYNC;
				mtk_stp_complete_frame(connsys);
			} else {
				stp->rx_pos = 0;
				stp->parse_state = STP_PARSE_DATA;
			}
			break;

		case STP_PARSE_DATA:
			stp->rx_buf[stp->rx_pos++] = b;
			if (stp->rx_pos == stp->pkt_len)
				stp->parse_state = STP_PARSE_CRC1;
			break;

		case STP_PARSE_CRC1:
			stp->rx_crc = b;
			stp->parse_state = STP_PARSE_CRC2;
			break;

		case STP_PARSE_CRC2:
			stp->rx_crc |= ((u16)b << 8);
			stp->parse_state = STP_PARSE_SYNC;
			mtk_stp_complete_frame(connsys);
			break;

		case STP_PARSE_RESYNC1:
			stp->parse_state = (b == 0x7F) ?
				STP_PARSE_RESYNC2 : STP_PARSE_RESYNC1;
			break;

		case STP_PARSE_RESYNC2:
			stp->parse_state = (b == 0x7F) ?
				STP_PARSE_RESYNC3 : STP_PARSE_RESYNC1;
			break;

		case STP_PARSE_RESYNC3:
			stp->parse_state = (b == 0x7F) ?
				STP_PARSE_RESYNC4 : STP_PARSE_RESYNC1;
			break;

		case STP_PARSE_RESYNC4:
			if (b == 0x7F) {
				stp->parse_state = STP_PARSE_SYNC;
			} else {
				stp->parse_state = STP_PARSE_RESYNC1;
			}
			break;

		default:
			stp->parse_state = STP_PARSE_SYNC;
			break;
		}
	}
}

int mtk_stp_send_raw(struct mtk_connsys_dev *connsys, enum mtk_connsys_stp_ch ch,
		     const u8 *buf, size_t len)
{
	struct mtk_stp_state *stp = &connsys->stp;
	unsigned long flags;
	u8 *frame_buf;
	u16 crc;
	int wait_ms = 0;
	int ret;

	if (!buf || !len || len > MTK_STP_MAX_PKT_LEN || ch >= MTK_STP_CH_MAX)
		return -EINVAL;

	frame_buf = kmalloc(len + 6, GFP_KERNEL);
	if (!frame_buf)
		return -ENOMEM;

	if (stp->mode == MTK_STP_MODE_MANDATORY) {
		frame_buf[0] = 0x80;
		frame_buf[1] = ((ch & 0x07) << 4) | ((len >> 8) & 0x0F);
		frame_buf[2] = len & 0xFF;
		frame_buf[3] = 0x00;
		memcpy(frame_buf + 4, buf, len);
		frame_buf[4 + len] = 0x00;
		frame_buf[5 + len] = 0x00;
		ret = mtk_btif_write(connsys->btif, frame_buf, len + 6);
		kfree(frame_buf);
		return ret;
	}

	if (stp->mode != MTK_STP_MODE_FULL) {
		kfree(frame_buf);
		return -ENODEV;
	}

	crc = crc16(0, buf, len);

	for (;;) {
		struct mtk_stp_tx_slot *slot;
		u8 seq;

		spin_lock_irqsave(&stp->lock, flags);
		if (stp->mode != MTK_STP_MODE_FULL) {
			spin_unlock_irqrestore(&stp->lock, flags);
			kfree(frame_buf);
			return -ENODEV;
		}

		if (stp->winspace == 0) {
			spin_unlock_irqrestore(&stp->lock, flags);
			if (wait_ms >= 1000) {
				kfree(frame_buf);
				return -ETIMEDOUT;
			}
			usleep_range(1000, 2000);
			wait_ms += 2;
			continue;
		}

		seq = stp->txseq;
		slot = &stp->tx_slots[seq];
		slot->type = ch;
		slot->len = len + 6;
		slot->frame[0] = 0x80 | ((seq & 0x07) << 3) | (stp->txack & 0x07);
		slot->frame[1] = ((ch & 0x07) << 4) | ((len >> 8) & 0x0F);
		slot->frame[2] = len & 0xFF;
		slot->frame[3] = (slot->frame[0] + slot->frame[1] +
				  slot->frame[2]) & 0xFF;
		memcpy(slot->frame + 4, buf, len);
		slot->frame[4 + len] = crc & 0xFF;
		slot->frame[5 + len] = (crc >> 8) & 0xFF;

		stp->txseq = (stp->txseq + 1) & 0x07;
		stp->winspace--;
		mod_timer(&stp->tx_timer,
			  jiffies + msecs_to_jiffies(MTK_STP_TX_TIMEOUT_MS));

		memcpy(frame_buf, slot->frame, slot->len);
		spin_unlock_irqrestore(&stp->lock, flags);

		ret = mtk_btif_write(connsys->btif, frame_buf, len + 6);
		kfree(frame_buf);
		return ret;
	}
}

/* =========================================================================
 * STP Power Saving Mode (PSM): Autonomous CONNSYS Sleep / Wakeup over BTIF
 * ========================================================================= */
static void mtk_stp_psm_sleep_work(struct work_struct *work)
{
	struct mtk_stp_state *stp =
		container_of(work, struct mtk_stp_state, psm_sleep_work.work);
	struct mtk_connsys_dev *connsys =
		container_of(stp, struct mtk_connsys_dev, stp);
	static const u8 sleep_param = 0x01;
	u8 evt[16];
	size_t evt_len = 0;
	int ret;

	guard(mutex)(&stp->psm_lock);
	if (!stp->psm_enabled || !stp->ready || stp->psm_state != MTK_PSM_ACT)
		return;

	/* Wait until STP TX window is completely drained before sleeping */
	if (stp->winspace < MTK_STP_WINSIZE) {
		mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
				 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
		return;
	}

	stp->psm_state = MTK_PSM_ACT_INACT;
	ret = mtk_wmt_cmd(connsys, WMT_OP_WAKEUP, &sleep_param, 1,
			  evt, sizeof(evt), &evt_len);
	if (ret || evt_len < 6 || evt[4] != 0x00 || evt[5] != 0x01) {
		dev_dbg(connsys->dev, "WMT_SLEEP_CMD rejected (ret=%d len=%zu)\n",
			ret, evt_len);
		stp->psm_state = MTK_PSM_ACT;
		return;
	}

	mtk_connsys_hw_bgf_irq_ctrl(connsys, true);
	mtk_btif_enter_dpidle(connsys->btif);
	stp->psm_state = MTK_PSM_INACT;
}

static void mtk_stp_psm_eirq_work(struct work_struct *work)
{
	struct mtk_stp_state *stp =
		container_of(work, struct mtk_stp_state, psm_eirq_work);
	struct mtk_connsys_dev *connsys =
		container_of(stp, struct mtk_connsys_dev, stp);
	static const u8 awake_param = 0x02;
	u8 evt[16];
	size_t evt_len = 0;
	int ret;

	guard(mutex)(&stp->psm_lock);
	if (stp->psm_state == MTK_PSM_ACT)
		return;

	stp->psm_state = MTK_PSM_INACT_ACT;
	mtk_btif_exit_dpidle(connsys->btif);

	ret = mtk_wmt_cmd(connsys, WMT_OP_WAKEUP, &awake_param, 1,
			  evt, sizeof(evt), &evt_len);
	if (ret)
		dev_warn(connsys->dev, "WMT_HOST_AWAKE_CMD failed (%d)\n", ret);

	stp->psm_state = MTK_PSM_ACT;
	if (stp->psm_enabled)
		mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
				 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
}

void mtk_stp_psm_bgf_irq(struct mtk_connsys_dev *connsys)
{
	queue_work(connsys->wq, &connsys->stp.psm_eirq_work);
}

void mtk_stp_psm_notify_wakeup_evt(struct mtk_connsys_dev *connsys)
{
	complete(&connsys->stp.psm_wake_comp);
}

int mtk_stp_psm_wake(struct mtk_connsys_dev *connsys)
{
	struct mtk_stp_state *stp = &connsys->stp;
	int ret;

	if (!stp->psm_enabled)
		return 0;

	guard(mutex)(&stp->psm_lock);
	if (stp->psm_state == MTK_PSM_ACT) {
		mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
				 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
		return 0;
	}

	stp->psm_state = MTK_PSM_INACT_ACT;
	mtk_connsys_hw_bgf_irq_ctrl(connsys, false);

	ret = mtk_btif_exit_dpidle(connsys->btif);
	if (ret) {
		stp->psm_state = MTK_PSM_INACT;
		return ret;
	}

	reinit_completion(&stp->psm_wake_comp);
	ret = mtk_btif_wakeup_consys(connsys->btif);
	if (ret) {
		stp->psm_state = MTK_PSM_INACT;
		return ret;
	}

	if (!wait_for_completion_timeout(&stp->psm_wake_comp,
					 msecs_to_jiffies(1000))) {
		dev_warn(connsys->dev, "Timeout waiting for WMT_WAKEUP_EVT\n");
		stp->psm_state = MTK_PSM_ACT;
		return -ETIMEDOUT;
	}

	stp->psm_state = MTK_PSM_ACT;
	mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
			 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
	return 0;
}

void mtk_stp_psm_enable(struct mtk_connsys_dev *connsys, bool en)
{
	struct mtk_stp_state *stp = &connsys->stp;

	if (!mtk_connsys_enable_psm || connsys->cfg.disable_deep_sleep)
		en = false;

	if (!en) {
		cancel_delayed_work_sync(&stp->psm_sleep_work);
		if (stp->psm_state != MTK_PSM_ACT)
			mtk_stp_psm_wake(connsys);
	}

	guard(mutex)(&stp->psm_lock);
	stp->psm_enabled = en;
	if (en && stp->ready)
		mod_delayed_work(connsys->wq, &stp->psm_sleep_work,
				 msecs_to_jiffies(MTK_STP_PSM_IDLE_MS));
}

void mtk_stp_reset_state(struct mtk_connsys_dev *connsys,
			 enum mtk_stp_mode mode)
{
	struct mtk_stp_state *stp = &connsys->stp;
	unsigned long flags;

	timer_delete_sync(&stp->tx_timer);
	cancel_work_sync(&stp->retry_work);

	spin_lock_irqsave(&stp->lock, flags);
	stp->mode = mode;
	stp->txseq = 0;
	stp->txack = 7;
	stp->rxack = 7;
	stp->winspace = MTK_STP_WINSIZE;
	stp->expected_rxseq = 0;
	stp->retry_count = 0;
	stp->parse_state = STP_PARSE_SYNC;
	stp->rx_pos = 0;
	stp->pkt_len = 0;
	spin_unlock_irqrestore(&stp->lock, flags);
}

void mtk_stp_set_ready(struct mtk_connsys_dev *connsys, bool ready)
{
	connsys->stp.ready = ready;
}

void mtk_stp_init(struct mtk_connsys_dev *connsys)
{
	struct mtk_stp_state *stp = &connsys->stp;

	spin_lock_init(&stp->lock);
	spin_lock_init(&stp->cb_lock);
	mutex_init(&stp->psm_lock);
	timer_setup(&stp->tx_timer, mtk_stp_tx_timeout, 0);
	INIT_WORK(&stp->retry_work, mtk_stp_retry_work);
	INIT_WORK(&stp->assert_work, mtk_stp_assert_work);
	INIT_DELAYED_WORK(&stp->psm_sleep_work, mtk_stp_psm_sleep_work);
	INIT_WORK(&stp->psm_eirq_work, mtk_stp_psm_eirq_work);
	init_completion(&stp->psm_wake_comp);
	stp->psm_state = MTK_PSM_ACT;
}

void mtk_stp_deinit(struct mtk_connsys_dev *connsys)
{
	struct mtk_stp_state *stp = &connsys->stp;

	mtk_stp_psm_enable(connsys, false);
	mtk_stp_reset_state(connsys, MTK_STP_MODE_DISABLED);
	cancel_work_sync(&stp->psm_eirq_work);
	cancel_work_sync(&stp->assert_work);
}
