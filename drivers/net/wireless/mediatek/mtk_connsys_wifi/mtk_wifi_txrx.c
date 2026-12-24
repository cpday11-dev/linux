// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (SOC2_2) Wi-Fi TX/RX Frame Engine (TXD_V1 / RXD_V1)
 *
 * - Management, Null/QoS-Null & EAPOL/802.1X frames: store-and-forward via
 *   HW TX Ring 15 (PORT=MCU, Q=1, PKT_FT=2, HEADER_FORMAT=802.11) with TXS
 *   PID tracking.
 * - Data frames: cut-through via HW TX Ring 0 (PORT=LMAC, PKT_FT=0,
 *   RFC1042 -> 802.3 Ethernet-II HW header translation with 802.11 fallback,
 *   32B TXD + 32B CONNAC_APPEND + 6 MiB EMI token buf).
 * - RX frames: drains MSDU_REPORT (PKT_TYPE=6), MCU events (0xE000), and
 *   data/mgmt frames (PKT_TYPE=2 / 0xE001) supporting both raw 802.11 and
 *   hardware-translated 802.3 frames (reconstructing 802.11 from Group 4).
 */

#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/if_ether.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "mtk_wifi.h"

/* Map mac80211 AC (0=VO,1=VI,2=BE,3=BK) -> CONNAC LMAC HW Q (0=BE,1=BK,2=VI,3=VO) */
static u8 mtk_wifi_ac_to_hwq(u16 ac)
{
	switch (ac) {
	case IEEE80211_AC_VO:
		return 3;
	case IEEE80211_AC_VI:
		return 2;
	case IEEE80211_AC_BK:
		return 1;
	default:
		return 0; /* IEEE80211_AC_BE */
	}
}

/* =========================================================================
 * Mgmt / Control TX Status PID Tracking (1 .. MTK_WIFI_MAX_PID)
 * ========================================================================= */
static u8 mtk_wifi_pid_alloc(struct mtk_wifi_dev *wf, struct sk_buff *skb)
{
	unsigned long flags;
	struct sk_buff *old = NULL;
	u8 pid;

	spin_lock_irqsave(&wf->pid_lock, flags);
	wf->next_pid++;
	if (wf->next_pid == 0 || wf->next_pid > MTK_WIFI_MAX_PID)
		wf->next_pid = 1;
	pid = wf->next_pid;
	old = wf->pid_skbs[pid];
	wf->pid_skbs[pid] = skb;
	spin_unlock_irqrestore(&wf->pid_lock, flags);

	if (old)
		ieee80211_free_txskb(wf->hw, old);

	return pid;
}

void mtk_wifi_handle_tx_done(struct mtk_wifi_dev *wf,
			     const struct mtk_evt_tx_done *ev)
{
	struct sk_buff *skb = NULL;
	unsigned long flags;

	if (ev->pkt_seq == 0 || ev->pkt_seq > MTK_WIFI_MAX_PID)
		return;

	spin_lock_irqsave(&wf->pid_lock, flags);
	skb = wf->pid_skbs[ev->pkt_seq];
	wf->pid_skbs[ev->pkt_seq] = NULL;
	spin_unlock_irqrestore(&wf->pid_lock, flags);

	if (skb) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

		ieee80211_tx_info_clear_status(info);
		if (ev->status == 0 && !(info->flags & IEEE80211_TX_CTL_NO_ACK))
			info->flags |= IEEE80211_TX_STAT_ACK;
		ieee80211_tx_status_irqsafe(wf->hw, skb);
	}
}

void mtk_wifi_pid_flush(struct mtk_wifi_dev *wf)
{
	unsigned long flags;
	struct sk_buff *skbs[MTK_WIFI_MAX_PID + 1];
	int i;

	spin_lock_irqsave(&wf->pid_lock, flags);
	for (i = 1; i <= MTK_WIFI_MAX_PID; i++) {
		skbs[i] = wf->pid_skbs[i];
		wf->pid_skbs[i] = NULL;
	}
	spin_unlock_irqrestore(&wf->pid_lock, flags);

	for (i = 1; i <= MTK_WIFI_MAX_PID; i++) {
		if (skbs[i])
			ieee80211_free_txskb(wf->hw, skbs[i]);
	}
}

/* =========================================================================
 * TXD_V1 Builder & TX Dispatch
 * ========================================================================= */
static void mtk_wifi_fill_txd_common(struct mtk_wifi_dev *wf,
				     struct mtk_mac_txd *txd,
				     struct ieee80211_sta *sta,
				     struct sk_buff *skb,
				     bool is_mcu_ring, u8 pid)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct mtk_wifi_vif *mvif = info->control.vif ?
		(struct mtk_wifi_vif *)info->control.vif->drv_priv : NULL;
	struct mtk_wifi_sta *msta = sta ?
		(struct mtk_wifi_sta *)sta->drv_priv : NULL;
	__le16 fc = hdr->frame_control;
	unsigned int hdr_len = ieee80211_hdrlen(fc);
	bool is_mcast = is_multicast_ether_addr(hdr->addr1);
	bool is_5g = (info->band == NL80211_BAND_5GHZ);
	u8 omac = mvif ? mvif->omac_idx : 0;
	u8 wmm_set = mvif ? mvif->wmm_set : 0;
	u8 wlan_idx;
	u8 tid = 0;
	u16 tx_ctrl = 0;

	memset(txd, 0, sizeof(*txd));

	if (is_mcast)
		wlan_idx = mvif ? mvif->bmc_wlan_idx : wf->default_wlan_idx;
	else if (msta && msta->valid)
		wlan_idx = msta->wlan_idx;
	else if (mvif && mvif->vif->type == NL80211_IFTYPE_STATION &&
		 mvif->ap_sta_idx < MTK_WIFI_MAX_WTBL)
		wlan_idx = mvif->ap_sta_idx;
	else
		wlan_idx = wf->default_wlan_idx;

	if (ieee80211_is_data_qos(fc))
		tid = ieee80211_get_tid(hdr) & 0x7;

	/* DW0: PSE header (4B) + 802.11 header + LLC SNAP (6B) in 16b words */
	txd->tx_byte_count = cpu_to_le16(sizeof(*txd) + skb->len);
	txd->ether_offset = (4 + hdr_len + 6) >> 1;
	if (is_mcu_ring) {
		txd->port_queue = TXD_PORT_MCU | (TXD_MCU_Q1 << TXD_QUEUE_SHIFT);
	} else {
		u8 hwq = is_mcast && mvif &&
			 mvif->vif->type == NL80211_IFTYPE_AP ?
			 TXD_LMAC_BMC0 :
			 (mtk_wifi_ac_to_hwq(skb_get_queue_mapping(skb)) +
			  wmm_set * 4);

		txd->port_queue = TXD_PORT_LMAC | (hwq << TXD_QUEUE_SHIFT);
	}

	/* DW1: 802.11 normal mode, 32-byte Long Format */
	txd->wlan_idx = wlan_idx;
	txd->hdr_format = TXD_HF_LONG_FMT | TXD_HF_80211_NORMAL |
			  ((hdr_len >> 1) & 0x1F);
	txd->hdr_pad = (tid & 0x7) << 5;
	txd->own_mac = ((omac & 0x3F) << TXD_OMAC_SHIFT) |
		       (is_mcu_ring ? TXD_PKT_FT_CMD : TXD_PKT_FT_CUT_THROUGH);

	/* DW2: [5:4] = 802.11 TYPE, [3:0] = 802.11 SUBTYPE */
	{
		u16 fc_val = le16_to_cpu(fc);

		txd->type_subtype =
			(((fc_val & IEEE80211_FCTL_FTYPE) >> 2) << 4) |
			((fc_val & IEEE80211_FCTL_STYPE) >> 4);
	}
	if (is_mcast)
		txd->frag |= TXD_FRAG_BMC;

	/* DW3: Retry limit, NO_ACK, and HW encryption */
	tx_ctrl = (30U << TXD_CTRL_REM_CNT_SHIFT);
	if (is_mcast || (info->flags & IEEE80211_TX_CTL_NO_ACK))
		tx_ctrl |= TXD_CTRL_NO_ACK;

	if (info->control.hw_key) {
		if (info->control.hw_key->cipher == WLAN_CIPHER_SUITE_AES_CMAC)
			txd->frag |= TXD_FRAG_BIP;
		else
			tx_ctrl |= TXD_CTRL_PROTECTED;
	}
	txd->tx_ctrl = cpu_to_le16(tx_ctrl);

	/* DW2/DW5/DW6: Fixed lowest basic rate & TXS for mgmt/EAPOL frames */
	if (is_mcu_ring) {
		txd->rem_tx_time = 62; /* ~2000 ms */
		txd->pwr_opt = TXD_PWR_FIXED_RATE | TXD_PWR_BA_DISABLE;
		txd->fixed_rate = cpu_to_le16(is_5g ? TXD_RATE_OFDM_6M :
						      TXD_RATE_CCK_1M);
		if (pid) {
			txd->pid = pid;
			txd->tx_status = TXD_TXS_TO_MCU;
		}
	}
}

static bool mtk_wifi_is_eapol(struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	unsigned int hdr_len = ieee80211_hdrlen(hdr->frame_control);

	if (!ieee80211_is_data(hdr->frame_control))
		return false;

	if (skb->len >= hdr_len + 8) {
		const u8 *llc = skb->data + hdr_len;

		if (llc[0] == 0xAA && llc[1] == 0xAA && llc[2] == 0x03 &&
		    llc[6] == 0x88 && llc[7] == 0x8E)
			return true;
	}
	return false;
}

static void mtk_wifi_tx_mcu_ring(struct mtk_wifi_dev *wf,
				 struct ieee80211_sta *sta,
				 struct sk_buff *skb)
{
	size_t total = sizeof(struct mtk_mac_txd) + skb->len;
	u8 *buf;
	u8 pid;
	int ret;

	if (total > MTK_WIFI_CMD_BUF_SIZE) {
		ieee80211_free_txskb(wf->hw, skb);
		return;
	}

	buf = kmalloc(total, GFP_ATOMIC);
	if (!buf) {
		ieee80211_free_txskb(wf->hw, skb);
		return;
	}

	pid = mtk_wifi_pid_alloc(wf, skb);
	mtk_wifi_fill_txd_common(wf, (struct mtk_mac_txd *)buf, sta, skb,
				 true, pid);
	memcpy(buf + sizeof(struct mtk_mac_txd), skb->data, skb->len);
	if (IEEE80211_SKB_CB(skb)->control.hw_key &&
	    IEEE80211_SKB_CB(skb)->control.hw_key->cipher != WLAN_CIPHER_SUITE_AES_CMAC) {
		struct ieee80211_hdr *b_hdr =
			(struct ieee80211_hdr *)(buf + sizeof(struct mtk_mac_txd));

		b_hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_PROTECTED);
	}

	ret = mtk_wifi_tx_ring_submit_raw(wf, MTK_TXQ_CMD, buf, total);
	kfree(buf);
	if (ret) {
		unsigned long flags;

		spin_lock_irqsave(&wf->pid_lock, flags);
		if (wf->pid_skbs[pid] == skb)
			wf->pid_skbs[pid] = NULL;
		spin_unlock_irqrestore(&wf->pid_lock, flags);
		ieee80211_free_txskb(wf->hw, skb);
	}
}

static bool mtk_wifi_build_eth_frame(struct sk_buff *skb, u8 *dst,
				     size_t *out_len)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;
	unsigned int hdr_len = ieee80211_hdrlen(fc);
	const u8 *llc, *da, *sa;
	size_t pay_len;

	if (skb->len < hdr_len + 8)
		return false;
	llc = skb->data + hdr_len;
	if (llc[0] != 0xAA || llc[1] != 0xAA || llc[2] != 0x03 ||
	    llc[3] != 0x00 || llc[4] != 0x00 ||
	    (llc[5] != 0x00 && llc[5] != 0xF8))
		return false;

	if (ieee80211_has_tods(fc) && !ieee80211_has_fromds(fc)) {
		da = hdr->addr3;
		sa = hdr->addr2;
	} else if (!ieee80211_has_tods(fc) && ieee80211_has_fromds(fc)) {
		da = hdr->addr1;
		sa = hdr->addr3;
	} else if (!ieee80211_has_tods(fc) && !ieee80211_has_fromds(fc)) {
		da = hdr->addr1;
		sa = hdr->addr2;
	} else {
		return false;
	}

	pay_len = skb->len - (hdr_len + 8);
	if (ETH_HLEN + pay_len > MTK_WIFI_MSDU_BUF_SIZE - 64)
		return false;

	ether_addr_copy(dst, da);
	ether_addr_copy(dst + 6, sa);
	dst[12] = llc[6];
	dst[13] = llc[7];
	memcpy(dst + ETH_HLEN, skb->data + hdr_len + 8, pay_len);
	*out_len = ETH_HLEN + pay_len;
	return true;
}

static void mtk_wifi_tx_data_ring(struct mtk_wifi_dev *wf,
				  struct ieee80211_sta *sta,
				  struct sk_buff *skb)
{
	struct mtk_wifi_msdu_token *tok;
	struct mtk_mac_txd *txd;
	struct mtk_connac_append *app;
	phys_addr_t payload_pa;
	size_t frame_len = skb->len;
	int token_id, ret;

	if (skb->len > MTK_WIFI_MSDU_BUF_SIZE - 64) {
		ieee80211_free_txskb(wf->hw, skb);
		return;
	}

	token_id = mtk_wifi_token_alloc(wf, skb);
	if (token_id < 0) {
		ieee80211_free_txskb(wf->hw, skb);
		return;
	}

	tok = &wf->tokens[token_id];
	txd = (struct mtk_mac_txd *)tok->virt;
	app = (struct mtk_connac_append *)(tok->virt + 32);
	payload_pa = tok->phys + 64;

	mtk_wifi_fill_txd_common(wf, txd, sta, skb, false, 0);

	/*
	 * SOC2_2 CE firmware runs cut-through data TX with hardware header
	 * translation enabled: translate standard RFC1042 802.11 data frames
	 * into 14-byte Ethernet-II frames, falling back to 802.11 normal mode
	 * for non-RFC1042 or 4-address frames.
	 */
	if (mtk_wifi_build_eth_frame(skb, tok->virt + 64, &frame_len)) {
		txd->tx_byte_count = cpu_to_le16(sizeof(*txd) + frame_len);
		txd->ether_offset = ((ETH_HLEN - 2) + 4) >> 1;
		txd->hdr_format = TXD_HF_LONG_FMT | TXD_HF_NON_80211 |
				  TXD_HF_ETH_II;
		txd->type_subtype = 0;
	} else {
		/* Bounce-copy 802.11 payload into 6 MiB EMI Region 18 slot */
		memcpy(tok->virt + 64, skb->data, skb->len);
		if (IEEE80211_SKB_CB(skb)->control.hw_key &&
		    IEEE80211_SKB_CB(skb)->control.hw_key->cipher !=
		    WLAN_CIPHER_SUITE_AES_CMAC) {
			struct ieee80211_hdr *b_hdr =
				(struct ieee80211_hdr *)(tok->virt + 64);

			b_hdr->frame_control |=
				cpu_to_le16(IEEE80211_FCTL_PROTECTED);
		}
	}

	/* Fill 32B CONNAC_APPEND cut-through descriptor */
	memset(app, 0, sizeof(*app));
	app->msdu_id[0] = cpu_to_le16((u16)token_id | TXD_MSDU_ID_VLD);
	app->ptr_len[0].ptr0 = cpu_to_le32(lower_32_bits(payload_pa));
	app->ptr_len[0].len0 = cpu_to_le16((frame_len & 0x0FFFU) |
					   ((upper_32_bits(payload_pa) & 0x7U) << 12) |
					   TXD_LEN_ML_V2);
	dma_wmb();

	ret = mtk_wifi_tx_ring_submit_cut_through(wf, MTK_TXQ_DATA0, token_id);
	if (ret)
		mtk_wifi_token_free(wf, token_id, false);
}

void mtk_wifi_tx_frame(struct mtk_wifi_dev *wf,
		       struct ieee80211_sta *sta, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;

	if (!wf->fw_running || wf->suspended || skb->len < 10) {
		ieee80211_free_txskb(wf->hw, skb);
		return;
	}

	if (!ieee80211_is_data_present(hdr->frame_control) ||
	    (info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO) ||
	    mtk_wifi_is_eapol(skb))
		mtk_wifi_tx_mcu_ring(wf, sta, skb);
	else
		mtk_wifi_tx_data_ring(wf, sta, skb);
}

/* =========================================================================
 * RX Parsing: MSDU Report, MCU Events, Raw 802.11 & 802.3 Reconstruction
 * ========================================================================= */
static void mtk_wifi_handle_msdu_report(struct mtk_wifi_dev *wf,
					const u8 *buf, size_t len)
{
	const struct mtk_msdu_report_hdr *hdr;
	const struct mtk_msdu_report_entry_v1 *entries;
	u16 cnt, i;
	u8 ver;

	if (len < sizeof(*hdr))
		return;

	hdr = (const struct mtk_msdu_report_hdr *)buf;
	cnt = le16_to_cpu(hdr->msdu_cnt_info) & 0x7F;
	ver = (le32_to_cpu(hdr->txd_ver_info) >> 16) & 0x7;

	if (ver == 0) {
		const __le16 *ids = (const __le16 *)(buf + sizeof(*hdr));
		size_t max_ids = (len - sizeof(*hdr)) / sizeof(__le16);

		if (cnt > max_ids)
			cnt = max_ids;
		for (i = 0; i < cnt; i++)
			mtk_wifi_token_free(wf, le16_to_cpu(ids[i]), true);
		return;
	}

	if (sizeof(*hdr) + cnt * sizeof(*entries) > len)
		cnt = (len - sizeof(*hdr)) / sizeof(*entries);

	entries = (const struct mtk_msdu_report_entry_v1 *)(buf + sizeof(*hdr));
	for (i = 0; i < cnt; i++) {
		u16 token_id = le16_to_cpu(entries[i].msdu_id) & 0x7FFF;

		mtk_wifi_token_free(wf, token_id, true);
	}
}

static struct sk_buff *mtk_wifi_rebuild_80211_from_eth(struct mtk_wifi_dev *wf,
						       const struct mtk_mac_rxd *rxd,
						       const struct mtk_rx_sts_group4 *g4,
						       const u8 *eth_frame,
						       size_t eth_len)
{
	static const u8 rfc1042_hdr[6] = { 0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00 };
	struct ethhdr eth;
	struct ieee80211_qos_hdr qhdr = {};
	struct sk_buff *skb;
	u16 fc, hdr_len;
	u8 bss_idx = (rxd->bssid_pf >> 2) & 0x3F;
	const u8 *bssid = NULL;
	bool is_qos;

	if (eth_len < ETH_HLEN)
		return NULL;
	memcpy(&eth, eth_frame, ETH_HLEN);

	if (bss_idx < MTK_WIFI_MAX_BSS && wf->vifs[bss_idx])
		bssid = wf->vifs[bss_idx]->bssid;

	/*
	 * Preserve IEEE80211_FCTL_PROTECTED for hardware-decrypted frames:
	 * mac80211 fast_rx requires the Protected bit to remain set alongside
	 * RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED | RX_FLAG_MIC_STRIPPED.
	 */
	fc = g4 ? le16_to_cpu(g4->frame_ctl) :
		  (IEEE80211_FTYPE_DATA | IEEE80211_STYPE_DATA |
		   IEEE80211_FCTL_FROMDS |
		   (((rxd->tid_sec_mode >> 4) & 0x0F) ?
		    IEEE80211_FCTL_PROTECTED : 0));
	is_qos = ieee80211_is_data_qos(cpu_to_le16(fc));
	hdr_len = is_qos ? sizeof(struct ieee80211_qos_hdr) :
			   sizeof(struct ieee80211_hdr_3addr);

	qhdr.frame_control = cpu_to_le16(fc);
	if (g4) {
		qhdr.seq_ctrl = g4->seq_frag;
		qhdr.qos_ctrl = g4->qos;
	}

	if (fc & IEEE80211_FCTL_FROMDS) {
		ether_addr_copy(qhdr.addr1, eth.h_dest);
		ether_addr_copy(qhdr.addr2, g4 ? g4->ta :
					    (bssid ?: eth.h_source));
		ether_addr_copy(qhdr.addr3, eth.h_source);
	} else if (fc & IEEE80211_FCTL_TODS) {
		ether_addr_copy(qhdr.addr1, bssid ?: eth.h_dest);
		ether_addr_copy(qhdr.addr2, g4 ? g4->ta : eth.h_source);
		ether_addr_copy(qhdr.addr3, eth.h_dest);
	} else {
		ether_addr_copy(qhdr.addr1, eth.h_dest);
		ether_addr_copy(qhdr.addr2, eth.h_source);
		ether_addr_copy(qhdr.addr3, bssid ?: eth.h_source);
	}

	skb = dev_alloc_skb(hdr_len + sizeof(rfc1042_hdr) + 2 +
			    (eth_len - ETH_HLEN));
	if (!skb)
		return NULL;

	skb_put_data(skb, &qhdr, hdr_len);
	skb_put_data(skb, rfc1042_hdr, sizeof(rfc1042_hdr));
	skb_put_data(skb, &eth.h_proto, 2);
	skb_put_data(skb, eth_frame + ETH_HLEN, eth_len - ETH_HLEN);
	return skb;
}

static void mtk_wifi_rx_80211_frame(struct mtk_wifi_dev *wf,
				    const u8 *buf, size_t len)
{
	const struct mtk_mac_rxd *rxd = (const struct mtk_mac_rxd *)buf;
	const struct mtk_rx_sts_group4 *g4 = NULL;
	const struct mtk_rx_sts_group3 *g3 = NULL;
	struct ieee80211_rx_status status = {};
	struct sk_buff *skb;
	u16 pkt_type = le16_to_cpu(rxd->pkt_type);
	u16 sflag = le16_to_cpu(rxd->status_flag);
	size_t off = sizeof(*rxd);
	size_t payload_len;
	u8 sec_mode = (rxd->tid_sec_mode >> 4) & 0x0F;
	u8 ch = rxd->chan_freq;

	if (!wf->hw_registered)
		return;

	if (sflag & (RXD_STATUS_FCS_ERR | RXD_STATUS_ICV_ERR))
		return;

	/* CRITICAL: Optional groups appear strictly in order 4 -> 1 -> 2 -> 3 */
	if (pkt_type & RXD_GROUP_VLD_4) {
		if (off + sizeof(*g4) > len)
			return;
		g4 = (const struct mtk_rx_sts_group4 *)(buf + off);
		off += sizeof(*g4);
	}
	if (pkt_type & RXD_GROUP_VLD_1) {
		if (off + sizeof(struct mtk_rx_sts_group1) > len)
			return;
		off += sizeof(struct mtk_rx_sts_group1);
	}
	if (pkt_type & RXD_GROUP_VLD_2) {
		if (off + sizeof(struct mtk_rx_sts_group2) > len)
			return;
		off += sizeof(struct mtk_rx_sts_group2);
	}
	if (pkt_type & RXD_GROUP_VLD_3) {
		if (off + sizeof(*g3) > len)
			return;
		g3 = (const struct mtk_rx_sts_group3 *)(buf + off);
		off += sizeof(*g3);
	}
	if (rxd->hdr_len & RXD_HDR_OFFSET_BIT)
		off += 2;

	if (off >= len)
		return;
	payload_len = len - off;

	if (rxd->hdr_len & RXD_HDR_TRAN_BIT) {
		skb = mtk_wifi_rebuild_80211_from_eth(wf, rxd, g4,
						      buf + off, payload_len);
	} else {
		if (payload_len < 10)
			return;
		skb = dev_alloc_skb(payload_len);
		if (skb)
			skb_put_data(skb, buf + off, payload_len);
	}
	if (!skb)
		return;

	if (ch >= 36) {
		status.band = NL80211_BAND_5GHZ;
		status.freq = ieee80211_channel_to_frequency(ch, NL80211_BAND_5GHZ);
	} else {
		status.band = NL80211_BAND_2GHZ;
		status.freq = ieee80211_channel_to_frequency(ch ?: 1,
							     NL80211_BAND_2GHZ);
	}

	if (g3) {
		u8 rcpi = le32_to_cpu(g3->rxv[3]) & 0xFF;

		if (rcpi > 0 && rcpi <= 220)
			status.signal = (s8)((int)rcpi / 2 - 110);
		else
			status.flag |= RX_FLAG_NO_SIGNAL_VAL;
	} else {
		status.flag |= RX_FLAG_NO_SIGNAL_VAL;
	}

	if (sec_mode != MTK_CIPHER_NONE &&
	    !(sflag & (RXD_STATUS_CM | RXD_STATUS_CLM))) {
		status.flag |= RX_FLAG_DECRYPTED | RX_FLAG_IV_STRIPPED |
			       RX_FLAG_MMIC_STRIPPED | RX_FLAG_MIC_STRIPPED;
		if (sflag & RXD_STATUS_TKIP_MIC_ERR)
			status.flag |= RX_FLAG_MMIC_ERROR;
	}

	memcpy(IEEE80211_SKB_RXCB(skb), &status, sizeof(status));
	ieee80211_rx_irqsafe(wf->hw, skb);
}

void mtk_wifi_handle_rx_buf(struct mtk_wifi_dev *wf, int ring_idx,
			    const u8 *buf, size_t len)
{
	const struct mtk_mac_rxd *rxd;
	u16 pkt_word, pkt_type;
	u16 rx_bytes;

	if (len < sizeof(struct mtk_msdu_report_hdr))
		return;

	rxd = (const struct mtk_mac_rxd *)buf;
	rx_bytes = le16_to_cpu(rxd->rx_byte_count);
	pkt_word = le16_to_cpu(rxd->pkt_type);
	pkt_type = (pkt_word & RXD_PKT_TYPE_MASK) >> RXD_PKT_TYPE_SHIFT;

	if (rx_bytes > len)
		rx_bytes = len;

	switch (pkt_type) {
	case RXD_PKT_TYPE_MSDU_REPORT:
		mtk_wifi_handle_msdu_report(wf, buf, rx_bytes);
		break;

	case RXD_PKT_TYPE_SW_DEFINED:
		if (rx_bytes < sizeof(*rxd))
			break;
		if ((pkt_word & RXD_SW_TYPE_MASK) == RXD_SW_TYPE_EVENT)
			mtk_wifi_mcu_handle_event(wf, buf + sizeof(*rxd),
						  rx_bytes - sizeof(*rxd));
		else if ((pkt_word & RXD_SW_TYPE_MASK) == RXD_SW_TYPE_FRAME)
			mtk_wifi_rx_80211_frame(wf, buf, rx_bytes);
		break;

	case RXD_PKT_TYPE_DATA:
		if (rx_bytes >= sizeof(*rxd))
			mtk_wifi_rx_80211_frame(wf, buf, rx_bytes);
		break;

	default:
		break;
	}
}
