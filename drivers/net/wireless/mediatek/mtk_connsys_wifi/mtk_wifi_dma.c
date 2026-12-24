// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (SOC2_2) Wi-Fi AXI WFDMA / PDMA, DMASHDL, 6 MiB EMI Pool,
 * Low-Power Ownership Handshake, and Threaded IRQ Engine.
 *
 * CRITICAL HARDWARE CONSTRAINT:
 * On MT6789, BL31/LK locks EMI MPU Region 18 (6 MiB pool attached to
 * wifi@18000000 via memory-region or emi-addr). CONNSYS Wi-Fi PDMA masters
 * can ONLY access this 6 MiB pool; all PDMA rings and TX/RX payload buffers
 * are bump-allocated inside it and bounce-copied to/from Linux sk_buffs.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/slab.h>

#include "mtk_wifi.h"

/* =========================================================================
 * 6 MiB EMI MPU Region 18 Pool Allocator
 * ========================================================================= */
static int mtk_wifi_pool_carve(struct mtk_wifi_dev *wf, size_t size,
			       void **virt_out, phys_addr_t *phys_out)
{
	size_t aligned = ALIGN(size, 8);

	if (wf->pool.offset + aligned > wf->pool.size) {
		dev_err(wf->dev, "6 MiB EMI pool exhausted (%zu + %zu > %zu)\n",
			wf->pool.offset, aligned, wf->pool.size);
		return -ENOMEM;
	}

	*virt_out = wf->pool.virt + wf->pool.offset;
	*phys_out = wf->pool.phys + wf->pool.offset;
	wf->pool.offset += aligned;
	return 0;
}

int mtk_wifi_dma_alloc_pool(struct mtk_wifi_dev *wf)
{
	struct device_node *np = wf->dev->of_node;
	u32 emi_addr = 0, emi_size = 0x600000;
	void *cmd_bufs;
	phys_addr_t cmd_bufs_phys;
	int i, ret;

	of_property_read_u32(np, "emi-size", &emi_size);
	if (emi_size < 0x5A0000)
		emi_size = 0x600000;

	wf->pool.size = emi_size;
	wf->pool.offset = 0;

	dma_set_mask_and_coherent(wf->dev, DMA_BIT_MASK(36));

	/*
	 * Path A: stock LK attaches a shared-dma-pool reserved-memory node to
	 * wifi@18000000. Path B: fallback to dynamic emi-addr + MEMREMAP_WC.
	 */
	ret = of_reserved_mem_device_init(wf->dev);
	if (!ret) {
		wf->pool.virt = dma_alloc_coherent(wf->dev, emi_size,
						   &wf->pool.dma_handle,
						   GFP_KERNEL);
		if (wf->pool.virt) {
			wf->pool.phys = (phys_addr_t)wf->pool.dma_handle;
			wf->pool.from_dma_coherent = true;
		} else {
			of_reserved_mem_device_release(wf->dev);
		}
	}

	if (!wf->pool.virt) {
		if (of_property_read_u32(np, "emi-addr", &emi_addr) || !emi_addr) {
			/* Fallback: inspect reserved-memory phandle base directly */
			struct device_node *rmem_np;
			struct reserved_mem *rmem = NULL;

			rmem_np = of_parse_phandle(np, "memory-region", 0);
			if (rmem_np) {
				rmem = of_reserved_mem_lookup(rmem_np);
				of_node_put(rmem_np);
			}
			if (!rmem || !rmem->base) {
				dev_err(wf->dev, "No Wi-Fi EMI DMA pool found\n");
				return -ENODEV;
			}
			wf->pool.phys = rmem->base;
			if (rmem->size)
				wf->pool.size = rmem->size;
		} else {
			wf->pool.phys = emi_addr;
		}

		wf->pool.virt = memremap(wf->pool.phys, wf->pool.size,
					 MEMREMAP_WC);
		if (!wf->pool.virt)
			return -ENOMEM;
		wf->pool.from_dma_coherent = false;
	}

	memset(wf->pool.virt, 0, wf->pool.size);

	/* Carve TX descriptor rings (HW 0, 1, 15, 3) */
	{
		static const u32 tx_hw_map[MTK_TXQ_NUM] = {
			[MTK_TXQ_DATA0] = WF_HW_TX_RING_DATA0,
			[MTK_TXQ_DATA1] = WF_HW_TX_RING_DATA1,
			[MTK_TXQ_CMD]   = WF_HW_TX_RING_CMD,
			[MTK_TXQ_FWDL]  = WF_HW_TX_RING_FWDL,
		};

		for (i = 0; i < MTK_TXQ_NUM; i++) {
			struct mtk_wifi_tx_ring *r = &wf->tx_rings[i];
			void *v;

			r->hw_idx = tx_hw_map[i];
			r->cnt = MTK_WIFI_TX_RING_SIZE;
			spin_lock_init(&r->lock);

			ret = mtk_wifi_pool_carve(wf,
						  r->cnt * sizeof(struct mtk_pdma_txd),
						  &v, &r->desc_phys);
			if (ret)
				goto err_free;
			r->desc = v;
		}
	}

	/* Carve RX descriptor rings (HW 0 data, HW 1 event/TFD) */
	wf->rx_rings[0].hw_idx = WF_HW_RX_RING_DATA;
	wf->rx_rings[0].cnt = MTK_WIFI_RX0_RING_SIZE;
	wf->rx_rings[0].buf_size = MTK_WIFI_RX0_BUF_SIZE;
	spin_lock_init(&wf->rx_rings[0].lock);
	ret = mtk_wifi_pool_carve(wf,
				  MTK_WIFI_RX0_RING_SIZE * sizeof(struct mtk_pdma_rxd),
				  (void **)&wf->rx_rings[0].desc,
				  &wf->rx_rings[0].desc_phys);
	if (ret)
		goto err_free;

	wf->rx_rings[1].hw_idx = WF_HW_RX_RING_EVT;
	wf->rx_rings[1].cnt = MTK_WIFI_RX1_RING_SIZE;
	wf->rx_rings[1].buf_size = MTK_WIFI_RX1_BUF_SIZE;
	spin_lock_init(&wf->rx_rings[1].lock);
	ret = mtk_wifi_pool_carve(wf,
				  MTK_WIFI_RX1_RING_SIZE * sizeof(struct mtk_pdma_rxd),
				  (void **)&wf->rx_rings[1].desc,
				  &wf->rx_rings[1].desc_phys);
	if (ret)
		goto err_free;

	/* Shared 512 x 4096B buffer pool for CMD & FWDL (FWDL ends before CMD) */
	ret = mtk_wifi_pool_carve(wf,
				  MTK_WIFI_TX_RING_SIZE * MTK_WIFI_CMD_BUF_SIZE,
				  &cmd_bufs, &cmd_bufs_phys);
	if (ret)
		goto err_free;
	wf->tx_rings[MTK_TXQ_CMD].bufs = cmd_bufs;
	wf->tx_rings[MTK_TXQ_CMD].bufs_phys = cmd_bufs_phys;
	wf->tx_rings[MTK_TXQ_CMD].buf_size = MTK_WIFI_CMD_BUF_SIZE;
	wf->tx_rings[MTK_TXQ_FWDL].bufs = cmd_bufs;
	wf->tx_rings[MTK_TXQ_FWDL].bufs_phys = cmd_bufs_phys;
	wf->tx_rings[MTK_TXQ_FWDL].buf_size = MTK_WIFI_CMD_BUF_SIZE;

	/* RX0 & RX1 preallocated payload buffers */
	ret = mtk_wifi_pool_carve(wf,
				  MTK_WIFI_RX0_RING_SIZE * MTK_WIFI_RX0_BUF_SIZE,
				  &wf->rx_rings[0].bufs,
				  &wf->rx_rings[0].bufs_phys);
	if (ret)
		goto err_free;

	ret = mtk_wifi_pool_carve(wf,
				  MTK_WIFI_RX1_RING_SIZE * MTK_WIFI_RX1_BUF_SIZE,
				  &wf->rx_rings[1].bufs,
				  &wf->rx_rings[1].bufs_phys);
	if (ret)
		goto err_free;

	/* 1536 x 1600B MSDU cut-through token bounce buffers */
	spin_lock_init(&wf->token_lock);
	wf->free_token_cnt = 0;
	for (i = 0; i < MTK_WIFI_MSDU_TOKEN_NUM; i++) {
		ret = mtk_wifi_pool_carve(wf, MTK_WIFI_MSDU_BUF_SIZE,
					  &wf->tokens[i].virt,
					  &wf->tokens[i].phys);
		if (ret)
			goto err_free;
		wf->tokens[i].skb = NULL;
		wf->tokens[i].in_use = false;
		wf->free_tokens[wf->free_token_cnt++] = i;
	}

	dev_info(wf->dev,
		 "Wi-Fi EMI DMA pool %pa (%zu/%zu KiB used, %s)\n",
		 &wf->pool.phys, wf->pool.offset / 1024, wf->pool.size / 1024,
		 wf->pool.from_dma_coherent ? "dma_coherent" : "memremap_wc");
	return 0;

err_free:
	mtk_wifi_dma_free_pool(wf);
	return ret;
}

void mtk_wifi_dma_free_pool(struct mtk_wifi_dev *wf)
{
	if (!wf->pool.virt)
		return;

	if (wf->pool.from_dma_coherent) {
		dma_free_coherent(wf->dev, wf->pool.size, wf->pool.virt,
				  wf->pool.dma_handle);
		of_reserved_mem_device_release(wf->dev);
	} else {
		memunmap(wf->pool.virt);
	}

	wf->pool.virt = NULL;
	wf->pool.phys = 0;
	wf->pool.offset = 0;
}

/* =========================================================================
 * Low-Power Ownership Handshake (CONN_HIF_ON_LPCTL 0x07000)
 * ========================================================================= */
int mtk_wifi_lp_own_get(struct mtk_wifi_dev *wf)
{
	u32 val;
	int i;

	guard(mutex)(&wf->lp_lock);
	wf->lp_refcnt++;
	if (!wf->fw_own)
		return 0;

	/* Request driver ownership */
	mtk_wf_wr(wf, WF_HIF_ON_LPCTL, WF_LPCTL_HOST_CLR_OWN);

	for (i = 0; i < 2000; i++) {
		val = mtk_wf_rr(wf, WF_HIF_ON_LPCTL);
		if (!(val & WF_LPCTL_HOST_SET_OWN)) {
			wf->fw_own = false;
			/* Check whether CONNSYS deep sleep reset PDMA pointers */
			if (mtk_wf_rr(wf, WF_CONN_DUMMY_CR) == WF_DUMMY_RESET_VAL) {
				int q;

				for (q = 0; q < MTK_TXQ_NUM; q++)
					wf->tx_rings[q].didx = 0;
				mtk_wf_wr(wf, WF_CONN_DUMMY_CR, WF_DUMMY_MAGIC_VAL);
			}
			return 0;
		}
		usleep_range(900, 1000);
	}

	wf->lp_refcnt--;
	dev_err(wf->dev, "Timeout acquiring Wi-Fi driver LP-OWN (lpctl=0x%08x)\n",
		mtk_wf_rr(wf, WF_HIF_ON_LPCTL));
	return -ETIMEDOUT;
}

void mtk_wifi_lp_own_put(struct mtk_wifi_dev *wf)
{
	guard(mutex)(&wf->lp_lock);
	if (wf->lp_refcnt > 0)
		wf->lp_refcnt--;

	if (wf->lp_refcnt > 0 || wf->fw_own)
		return;

	if (!wf->suspended)
		return;

	mtk_wf_wr(wf, WF_CONN_DUMMY_CR, WF_DUMMY_MAGIC_VAL);
	mtk_wf_wr(wf, WF_HIF_ON_LPCTL, WF_LPCTL_HOST_SET_OWN);
	wf->fw_own = true;
}

/* =========================================================================
 * DMASHDL & WPDMA Initialization (SOC2_1X1)
 * ========================================================================= */
void mtk_wifi_dmashdl_init(struct mtk_wifi_dev *wf)
{
	int g;

	/* PLE max=0x001, PSE max=0x018 (3 KiB) */
	mtk_wf_rmw(wf, WF_DMASHDL_PKT_MAX_SIZE, 0x0FFF0FFFU, 0x00180001U);
	/* Enable refill for groups 0 & 1 only; disable groups 2..15 */
	mtk_wf_wr(wf, WF_DMASHDL_REFILL_CTRL, 0xFFFC0000U);
	mtk_wf_wr(wf, WF_DMASHDL_GROUP_CTRL(0), 0x0FFF0003U);
	mtk_wf_wr(wf, WF_DMASHDL_GROUP_CTRL(1), 0x0FFF0003U);
	for (g = 2; g <= 14; g++)
		mtk_wf_wr(wf, WF_DMASHDL_GROUP_CTRL(g), 0);
	/* WMM0 AC0..3 -> group 0; WMM1 AC10..13 -> group 1 */
	mtk_wf_wr(wf, WF_DMASHDL_Q_MAP0, 0x11110000U);
}

static void mtk_wifi_pdma_wait_idle(struct mtk_wifi_dev *wf)
{
	u32 val;

	readl_poll_timeout(wf->csr_base + WF_WPDMA_GLO_CFG, val,
			   !(val & (WF_GLO_TX_DMA_BUSY | WF_GLO_RX_DMA_BUSY)),
			   1000, 100000);
}

void mtk_wifi_pdma_enable(struct mtk_wifi_dev *wf, bool en)
{
	if (!en) {
		mtk_wf_wr(wf, WF_WPDMA_INT_MSK, 0);
		mtk_wf_rmw(wf, WF_WPDMA_GLO_CFG,
			   WF_GLO_TX_DMA_EN | WF_GLO_RX_DMA_EN, 0);
		mtk_wf_wr(wf, WF_WPDMA_PAUSE_TX_Q, 0);
		mtk_wf_wr(wf, WF_MCU2HOST_SW_INT_ENA, WF_MCU2HOST_ERR_MASK);
		mtk_wf_rmw(wf, WF_PDMA_APSRC_ACK_LOCK, BIT(4), BIT(4));
		mtk_wifi_pdma_wait_idle(wf);
		return;
	}

	mtk_wf_wr(wf, WF_WPDMA_INT_MSK, WF_INT_ALL_MASK);
	mtk_wf_rmw(wf, WF_WPDMA_GLO_CFG,
		   WF_GLO_TX_DMA_EN | WF_GLO_RX_DMA_EN |
		   WF_GLO_BT_SIZE_MASK | WF_GLO_TX_WB_DDONE |
		   WF_GLO_MULTI_DMA_MASK | WF_GLO_FIFO_LITTLE_ENDIAN |
		   WF_GLO_ADDR_EXT_EN | WF_GLO_CLK_GATE_DIS,
		   WF_GLO_TX_DMA_EN | WF_GLO_RX_DMA_EN |
		   WF_GLO_BT_SIZE_3 | WF_GLO_TX_WB_DDONE |
		   WF_GLO_MULTI_DMA_2 | WF_GLO_FIFO_LITTLE_ENDIAN |
		   WF_GLO_ADDR_EXT_EN | WF_GLO_CLK_GATE_DIS);
	mtk_wf_wr(wf, WF_WPDMA_PAUSE_TX_Q, 0);
	mtk_wf_wr(wf, WF_MCU2HOST_SW_INT_ENA, WF_MCU2HOST_ERR_MASK);
	mtk_wf_rmw(wf, WF_PDMA_APSRC_ACK_LOCK, BIT(4), BIT(4));
	mtk_wf_wr(wf, WF_WPDMA_PAUSE_RX_Q_TH10, 0x00020002U);
	mtk_wf_wr(wf, WF_WPDMA_PAUSE_RX_Q_TH32, 0x00020002U);
}

void mtk_wifi_pdma_fwdl_bypass(struct mtk_wifi_dev *wf, bool en)
{
	mtk_wf_rmw(wf, WF_WPDMA_GLO_CFG, WF_GLO_BYPASS_DMASHDL_TX3,
		   en ? WF_GLO_BYPASS_DMASHDL_TX3 : 0);
}

static void mtk_wifi_program_tx_ring(struct mtk_wifi_dev *wf,
				     struct mtk_wifi_tx_ring *r)
{
	u32 base = WF_TX_RING_BASE(r->hw_idx);
	u32 i;

	for (i = 0; i < r->cnt; i++) {
		r->desc[i].sdp0 = 0;
		r->desc[i].ctrl = cpu_to_le32(PDMA_TXD_DDONE);
		r->desc[i].sdp1 = 0;
		r->desc[i].sdp0_ext = 0;
		r->desc[i].sdp1_ext = 0;
	}
	dma_wmb();

	r->cidx = 0;
	r->didx = 0;
	mtk_wf_wr(wf, base + WF_RING_CTRL0_BASE, lower_32_bits(r->desc_phys));
	mtk_wf_wr(wf, base + WF_RING_CTRL1_CNT, r->cnt);
	mtk_wf_wr(wf, base + WF_RING_CTRL2_CIDX, 0);
	mtk_wf_wr(wf, WF_TX_RING_EXT(r->hw_idx),
		  upper_32_bits(r->desc_phys) & 0xF);
}

static void mtk_wifi_program_rx_ring(struct mtk_wifi_dev *wf,
				     struct mtk_wifi_rx_ring *r)
{
	u32 base = WF_RX_RING_BASE(r->hw_idx);
	u32 i;

	for (i = 0; i < r->cnt; i++) {
		phys_addr_t pa = r->bufs_phys + (phys_addr_t)i * r->buf_size;

		r->desc[i].sdp0 = cpu_to_le32(lower_32_bits(pa));
		r->desc[i].ctrl = cpu_to_le32((r->buf_size << PDMA_RXD_SDL0_SHIFT) &
					      PDMA_RXD_SDL0_MASK);
		r->desc[i].sdp1 = cpu_to_le32(upper_32_bits(pa) & 0xF);
		r->desc[i].rxinfo = 0;
	}
	dma_wmb();

	r->cidx = r->cnt - 1;
	mtk_wf_wr(wf, base + WF_RING_CTRL0_BASE, lower_32_bits(r->desc_phys));
	mtk_wf_wr(wf, base + WF_RING_CTRL1_CNT, r->cnt);
	mtk_wf_wr(wf, base + WF_RING_CTRL2_CIDX, r->cidx);
	mtk_wf_wr(wf, WF_RX_RING_EXT(r->hw_idx),
		  upper_32_bits(r->desc_phys) & 0xF);
}

int mtk_wifi_pdma_init(struct mtk_wifi_dev *wf, bool reset_hif)
{
	int i;

	mtk_wf_wr(wf, WF_HIF_ON_IRQ_ENA, BIT(0));
	mtk_wifi_pdma_enable(wf, false);
	mtk_wf_wr(wf, WF_WPDMA_RST_PTR, 0xFFFFFFFFU);

	if (reset_hif) {
		u32 val;

		mtk_wf_rmw(wf, WF_PDMA_SLP_PROT, WF_PDMA_SLP_PROT_EN,
			   WF_PDMA_SLP_PROT_EN);
		readl_poll_timeout(wf->csr_base + WF_PDMA_SLP_PROT, val,
				   val & WF_PDMA_SLP_PROT_RDY, 10, 20000);
		mtk_wf_wr(wf, WF_CONN_HIF_RST, 0x20);
		mtk_wf_wr(wf, WF_CONN_HIF_RST, 0x30);
		mtk_wf_rmw(wf, WF_PDMA_SLP_PROT, WF_PDMA_SLP_PROT_EN, 0);
	}

	for (i = 0; i < MTK_TXQ_NUM; i++)
		mtk_wifi_program_tx_ring(wf, &wf->tx_rings[i]);

	mtk_wifi_program_rx_ring(wf, &wf->rx_rings[0]);
	mtk_wifi_program_rx_ring(wf, &wf->rx_rings[1]);

	mtk_wifi_dmashdl_init(wf);
	mtk_wifi_pdma_enable(wf, true);
	mtk_wf_wr(wf, WF_CONN_DUMMY_CR, WF_DUMMY_MAGIC_VAL);

	return 0;
}

/* =========================================================================
 * MSDU Cut-Through Token Management
 * ========================================================================= */
int mtk_wifi_token_alloc(struct mtk_wifi_dev *wf, struct sk_buff *skb)
{
	unsigned long flags;
	int id = -ENOSPC;

	spin_lock_irqsave(&wf->token_lock, flags);
	if (wf->free_token_cnt > 0) {
		id = wf->free_tokens[--wf->free_token_cnt];
		wf->tokens[id].skb = skb;
		wf->tokens[id].in_use = true;
		if (wf->free_token_cnt < 32 && !wf->tx_queues_stopped &&
		    wf->hw_registered) {
			wf->tx_queues_stopped = true;
			ieee80211_stop_queues(wf->hw);
		}
	}
	spin_unlock_irqrestore(&wf->token_lock, flags);

	return id;
}

void mtk_wifi_token_free(struct mtk_wifi_dev *wf, u16 token_id, bool tx_ok)
{
	struct sk_buff *skb = NULL;
	unsigned long flags;

	if (token_id >= MTK_WIFI_MSDU_TOKEN_NUM)
		return;

	spin_lock_irqsave(&wf->token_lock, flags);
	if (wf->tokens[token_id].in_use) {
		skb = wf->tokens[token_id].skb;
		wf->tokens[token_id].skb = NULL;
		wf->tokens[token_id].in_use = false;
		wf->free_tokens[wf->free_token_cnt++] = token_id;
		if (wf->tx_queues_stopped && wf->free_token_cnt >= 128 &&
		    wf->hw_registered) {
			wf->tx_queues_stopped = false;
			ieee80211_wake_queues(wf->hw);
		}
	}
	spin_unlock_irqrestore(&wf->token_lock, flags);

	if (skb) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

		ieee80211_tx_info_clear_status(info);
		if (tx_ok && !(info->flags & IEEE80211_TX_CTL_NO_ACK))
			info->flags |= IEEE80211_TX_STAT_ACK;
		ieee80211_tx_status_irqsafe(wf->hw, skb);
	}
}

void mtk_wifi_tokens_flush(struct mtk_wifi_dev *wf)
{
	int i;

	for (i = 0; i < MTK_WIFI_MSDU_TOKEN_NUM; i++)
		mtk_wifi_token_free(wf, i, false);
}

/* =========================================================================
 * TX Submission (CMD/FWDL/Mgmt Store-and-Forward & Data Cut-Through)
 * ========================================================================= */
int mtk_wifi_tx_ring_submit_raw(struct mtk_wifi_dev *wf,
				enum mtk_wifi_sw_tx_ring qid,
				const void *data, size_t len)
{
	struct mtk_wifi_tx_ring *r = &wf->tx_rings[qid];
	unsigned long flags;
	u32 idx, next_idx, didx;
	phys_addr_t pa;
	void *va;

	if (len > r->buf_size)
		return -EMSGSIZE;

	spin_lock_irqsave(&r->lock, flags);
	didx = mtk_wf_rr(wf, WF_TX_RING_BASE(r->hw_idx) + WF_RING_CTRL3_DIDX);
	r->didx = didx;
	next_idx = (r->cidx + 1) % r->cnt;
	if (next_idx == didx) {
		spin_unlock_irqrestore(&r->lock, flags);
		return -EBUSY;
	}

	idx = r->cidx;
	va = r->bufs + (size_t)idx * r->buf_size;
	pa = r->bufs_phys + (phys_addr_t)idx * r->buf_size;

	memcpy(va, data, len);

	r->desc[idx].sdp0 = cpu_to_le32(lower_32_bits(pa));
	r->desc[idx].sdp0_ext = cpu_to_le16(upper_32_bits(pa) & 0xF);
	r->desc[idx].sdp1 = 0;
	r->desc[idx].sdp1_ext = 0;
	r->desc[idx].ctrl = cpu_to_le32((((u32)len << PDMA_TXD_SDL0_SHIFT) &
					 PDMA_TXD_SDL0_MASK) | PDMA_TXD_LS0);

	dma_wmb();
	r->cidx = next_idx;
	mtk_wf_wr(wf, WF_TX_RING_BASE(r->hw_idx) + WF_RING_CTRL2_CIDX, r->cidx);
	spin_unlock_irqrestore(&r->lock, flags);

	return 0;
}

int mtk_wifi_tx_ring_submit_cut_through(struct mtk_wifi_dev *wf,
					enum mtk_wifi_sw_tx_ring qid,
					u16 token_id)
{
	struct mtk_wifi_tx_ring *r = &wf->tx_rings[qid];
	phys_addr_t pa = wf->tokens[token_id].phys;
	unsigned long flags;
	u32 idx, next_idx, didx;

	spin_lock_irqsave(&r->lock, flags);
	didx = mtk_wf_rr(wf, WF_TX_RING_BASE(r->hw_idx) + WF_RING_CTRL3_DIDX);
	r->didx = didx;
	next_idx = (r->cidx + 1) % r->cnt;
	if (next_idx == didx) {
		spin_unlock_irqrestore(&r->lock, flags);
		return -EBUSY;
	}

	idx = r->cidx;
	/* Cut-through PDMA fetches 64B: 32B HW_MAC_TX_DESC + 32B CONNAC_APPEND */
	r->desc[idx].sdp0 = cpu_to_le32(lower_32_bits(pa));
	r->desc[idx].sdp0_ext = cpu_to_le16(upper_32_bits(pa) & 0xF);
	r->desc[idx].sdp1 = 0;
	r->desc[idx].sdp1_ext = 0;
	r->desc[idx].ctrl = cpu_to_le32(((64U << PDMA_TXD_SDL0_SHIFT) &
					 PDMA_TXD_SDL0_MASK) | PDMA_TXD_LS0);

	dma_wmb();
	r->cidx = next_idx;
	mtk_wf_wr(wf, WF_TX_RING_BASE(r->hw_idx) + WF_RING_CTRL2_CIDX, r->cidx);
	spin_unlock_irqrestore(&r->lock, flags);

	return 0;
}

/* =========================================================================
 * RX Ring Draining (Polling for FWDL + Interrupt-Driven Runtime)
 * ========================================================================= */
int mtk_wifi_rx1_poll_once(struct mtk_wifi_dev *wf, void *dst, size_t max_len,
			   size_t *out_len, unsigned int timeout_ms)
{
	struct mtk_wifi_rx_ring *r = &wf->rx_rings[1];
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);

	while (time_before(jiffies, deadline)) {
		u32 next = (r->cidx + 1) % r->cnt;
		u32 ctrl = le32_to_cpu(READ_ONCE(r->desc[next].ctrl));

		if (ctrl & PDMA_RXD_DDONE) {
			u32 len = (ctrl & PDMA_RXD_SDL0_MASK) >>
				  PDMA_RXD_SDL0_SHIFT;
			void *va = r->bufs + (size_t)next * r->buf_size;

			dma_rmb();
			if (dst && max_len)
				memcpy(dst, va, min_t(size_t, len, max_len));
			if (out_len)
				*out_len = len;

			r->desc[next].ctrl = cpu_to_le32((r->buf_size <<
							  PDMA_RXD_SDL0_SHIFT) &
							 PDMA_RXD_SDL0_MASK);
			dma_wmb();
			r->cidx = next;
			mtk_wf_wr(wf, WF_RX_RING_BASE(r->hw_idx) +
				      WF_RING_CTRL2_CIDX, r->cidx);
			return 0;
		}
		usleep_range(50, 100);
	}

	return -ETIMEDOUT;
}

static int mtk_wifi_drain_rx_ring(struct mtk_wifi_dev *wf, int ring_idx)
{
	struct mtk_wifi_rx_ring *r = &wf->rx_rings[ring_idx];
	int count = 0;

	while (count < r->cnt) {
		u32 next = (r->cidx + 1) % r->cnt;
		u32 ctrl = le32_to_cpu(READ_ONCE(r->desc[next].ctrl));
		u32 len;
		void *va;

		if (!(ctrl & PDMA_RXD_DDONE))
			break;

		dma_rmb();
		len = (ctrl & PDMA_RXD_SDL0_MASK) >> PDMA_RXD_SDL0_SHIFT;
		va = r->bufs + (size_t)next * r->buf_size;

		if ((ctrl & PDMA_RXD_LS0) && len > 0 && len <= r->buf_size)
			mtk_wifi_handle_rx_buf(wf, ring_idx, va, len);

		r->desc[next].ctrl = cpu_to_le32((r->buf_size <<
						  PDMA_RXD_SDL0_SHIFT) &
						 PDMA_RXD_SDL0_MASK);
		r->desc[next].rxinfo = 0;
		dma_wmb();

		r->cidx = next;
		mtk_wf_wr(wf, WF_RX_RING_BASE(r->hw_idx) + WF_RING_CTRL2_CIDX,
			  r->cidx);
		count++;
	}

	return count;
}

void mtk_wifi_irq_enable(struct mtk_wifi_dev *wf, bool en)
{
	if (wf->irq < 0)
		return;

	if (en && !wf->irq_enabled) {
		wf->irq_enabled = true;
		enable_irq(wf->irq);
	} else if (!en && wf->irq_enabled) {
		wf->irq_enabled = false;
		disable_irq(wf->irq);
	}
}

irqreturn_t mtk_wifi_irq_thread(int irq, void *data)
{
	struct mtk_wifi_dev *wf = data;
	int loops;

	if (!wf->fw_running)
		return IRQ_HANDLED;

	if (mtk_wifi_lp_own_get(wf))
		return IRQ_HANDLED;

	for (loops = 0; loops < 32; loops++) {
		u32 sta = mtk_wf_rr(wf, WF_WPDMA_INT_STA);

		if (!sta)
			break;

		/* Immediately W1C */
		mtk_wf_wr(wf, WF_WPDMA_INT_STA, sta);

		if (sta & WF_INT_MCU2HOST_SW) {
			u32 sw_sta = mtk_wf_rr(wf, WF_MCU2HOST_SW_INT_STA);

			if (sw_sta) {
				mtk_wf_wr(wf, WF_MCU2HOST_SW_INT_STA, sw_sta);
				dev_warn(wf->dev, "Wi-Fi MCU2HOST SW IRQ: 0x%08x\n",
					 sw_sta);
			}
		}

		/* Drain RX Ring 1 (MCU events + TX_FREE_DONE) first, then RX0 */
		if (sta & WF_INT_RX_DONE_1)
			mtk_wifi_drain_rx_ring(wf, 1);
		if (sta & WF_INT_RX_DONE_0)
			mtk_wifi_drain_rx_ring(wf, 0);
	}

	mtk_wifi_lp_own_put(wf);
	return IRQ_HANDLED;
}
