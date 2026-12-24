// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (SOC2_2) Wi-Fi MCU Command & Event Protocol Layer
 *
 * Implements the exact SOC2_2 / gen4m CE firmware command/event protocol
 * over HW TX Ring 15 and HW RX Ring 1: capability negotiation, NVRAM RF
 * calibration download, BSS/STA/WTBL lifecycle, channel privilege, HW scan,
 * WMM, beacon template upload, HW crypto keys (with WTBL 0..3 BIP handling),
 * power save, and WoWLAN/suspend control.
 */

#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "mtk_wifi.h"

/* =========================================================================
 * Core MCU Command / Event Exchange
 * ========================================================================= */
int mtk_wifi_mcu_send_cmd(struct mtk_wifi_dev *wf, u8 cid, bool set_cmd,
			  const void *payload, size_t len,
			  bool wait_resp, u8 expect_eid,
			  void *resp_buf, size_t resp_sz, size_t *resp_len)
{
	struct mtk_wifi_cmd_hdr *hdr;
	size_t total = ALIGN(sizeof(*hdr) + len, 4);
	u8 *buf;
	u8 seq;
	int ret;

	if (total > MTK_WIFI_CMD_BUF_SIZE)
		return -EMSGSIZE;

	ret = mtk_wifi_lp_own_get(wf);
	if (ret)
		return ret;

	buf = kzalloc(total, GFP_KERNEL);
	if (!buf) {
		mtk_wifi_lp_own_put(wf);
		return -ENOMEM;
	}

	guard(mutex)(&wf->mcu_lock);

	seq = (u8)atomic_inc_return(&wf->mcu_seq);
	if (seq == 0)
		seq = (u8)atomic_inc_return(&wf->mcu_seq);

	hdr = (struct mtk_wifi_cmd_hdr *)buf;
	hdr->hw_tx_byte_count = cpu_to_le16(total);
	hdr->hw_pq_id = cpu_to_le16(WIFI_CMD_PQ_ID);
	hdr->hw_hdr_fmt = WIFI_CMD_PKT_TYPE_ID;
	hdr->hw_pkt_ft = TXD_PKT_FT_CMD;
	hdr->length = cpu_to_le16(total - 32);
	hdr->cid = cid;
	hdr->pkt_type_id = WIFI_CMD_PKT_TYPE_ID;
	hdr->set_query = set_cmd ? 1 : 0;
	hdr->seq_num = seq;
	hdr->s2d_index = WIFI_CMD_S2D_H2N_H2C;

	if (len && payload)
		memcpy(buf + sizeof(*hdr), payload, len);

	if (wait_resp) {
		reinit_completion(&wf->mcu_comp);
		WRITE_ONCE(wf->mcu_wait_seq, seq);
		WRITE_ONCE(wf->mcu_wait_eid, expect_eid);
		WRITE_ONCE(wf->mcu_waiting, true);
	}

	ret = mtk_wifi_tx_ring_submit_raw(wf, MTK_TXQ_CMD, buf, total);
	kfree(buf);
	if (ret) {
		if (wait_resp)
			WRITE_ONCE(wf->mcu_waiting, false);
		mtk_wifi_lp_own_put(wf);
		return ret;
	}

	if (wait_resp) {
		if (!wait_for_completion_timeout(&wf->mcu_comp,
						 msecs_to_jiffies(2000))) {
			WRITE_ONCE(wf->mcu_waiting, false);
			dev_err(wf->dev, "MCU cmd 0x%02x (seq=%u) timed out\n",
				cid, seq);
			mtk_wifi_lp_own_put(wf);
			return -ETIMEDOUT;
		}
		if (resp_buf && resp_sz) {
			size_t copy = min(wf->mcu_resp_len, resp_sz);

			memcpy(resp_buf, wf->mcu_resp, copy);
		}
		if (resp_len)
			*resp_len = wf->mcu_resp_len;
	}

	mtk_wifi_lp_own_put(wf);
	return 0;
}

void mtk_wifi_mcu_handle_event(struct mtk_wifi_dev *wf,
			       const u8 *buf, size_t len)
{
	const struct mtk_wifi_evt_hdr *eh;
	const u8 *body;
	size_t body_len;

	if (len < sizeof(*eh))
		return;

	eh = (const struct mtk_wifi_evt_hdr *)buf;
	body = buf + sizeof(*eh);
	body_len = len - sizeof(*eh);

	/* Match synchronous pending MCU query/response first */
	if (READ_ONCE(wf->mcu_waiting) &&
	    eh->seq_num == READ_ONCE(wf->mcu_wait_seq) &&
	    (!READ_ONCE(wf->mcu_wait_eid) ||
	     eh->eid == READ_ONCE(wf->mcu_wait_eid) ||
	     eh->eid == EID_CMD_RESULT)) {
		size_t copy = min(body_len, sizeof(wf->mcu_resp));

		memcpy(wf->mcu_resp, body, copy);
		wf->mcu_resp_len = copy;
		WRITE_ONCE(wf->mcu_waiting, false);
		complete(&wf->mcu_comp);
		return;
	}

	switch (eh->eid) {
	case EID_SCAN_DONE:
		if (wf->scanning && wf->hw_registered) {
			struct cfg80211_scan_info info = { .aborted = false };

			wf->scanning = false;
			ieee80211_scan_completed(wf->hw, &info);
		}
		break;

	case EID_CH_PRIVILEGE:
		if (body_len >= sizeof(struct mtk_cmd_ch_privilege)) {
			const struct mtk_cmd_ch_privilege *ev =
				(const struct mtk_cmd_ch_privilege *)body;

			if (ev->token_id == READ_ONCE(wf->ch_priv_wait_token)) {
				wf->ch_priv_status = ev->action;
				complete(&wf->ch_priv_comp);
			}
		}
		break;

	case EID_ACTIVATE_STA_REC:
		complete(&wf->sta_act_comp);
		break;

	case EID_ADD_PKEY_DONE:
		complete(&wf->pkey_comp);
		break;

	case EID_TX_DONE:
		if (body_len >= sizeof(struct mtk_evt_tx_done))
			mtk_wifi_handle_tx_done(wf,
						(const struct mtk_evt_tx_done *)body);
		break;

	case EID_BSS_BEACON_TIMEOUT:
		if (body_len >= sizeof(struct mtk_evt_bss_bcn_timeout)) {
			const struct mtk_evt_bss_bcn_timeout *ev =
				(const struct mtk_evt_bss_bcn_timeout *)body;

			if (ev->bss_idx < MTK_WIFI_MAX_BSS &&
			    wf->vifs[ev->bss_idx] &&
			    wf->vifs[ev->bss_idx]->connected)
				ieee80211_connection_loss(wf->vifs[ev->bss_idx]->vif);
		}
		break;

	case EID_CMD_RESULT:
		dev_dbg(wf->dev, "MCU unsupported/error event (seq=%u)\n",
			eh->seq_num);
		break;

	default:
		break;
	}
}

/* =========================================================================
 * Boot Sequence: Capability V2, Basic Config, Domain, NVRAM, DBDC
 * ========================================================================= */
static void mtk_wifi_parse_cap_v2(struct mtk_wifi_dev *wf, const u8 *buf,
				  size_t len)
{
	const struct mtk_evt_cap_v2_hdr *hdr;
	size_t off = sizeof(*hdr);
	u16 i, cnt;

	/* Safe SOC2_1X1 defaults */
	wf->hw_bssid_num = MTK_WIFI_MAX_BSS;
	wf->wmm_set_num = 2;
	wf->wtbl_entry_num = MTK_WIFI_MAX_WTBL;
	wf->cap_vht = true;
	wf->cap_5g = true;

	if (len < sizeof(*hdr))
		return;

	hdr = (const struct mtk_evt_cap_v2_hdr *)buf;
	cnt = le16_to_cpu(hdr->total_elements);

	for (i = 0; i < cnt && off + sizeof(struct mtk_cap_v2_elem_hdr) <= len;
	     i++) {
		const struct mtk_cap_v2_elem_hdr *el =
			(const struct mtk_cap_v2_elem_hdr *)(buf + off);
		u32 tag = le32_to_cpu(el->tag_type);
		u32 blen = le32_to_cpu(el->body_len);
		const u8 *b = buf + off + sizeof(*el);

		if (off + sizeof(*el) + blen > len)
			break;

		switch (tag) {
		case TAG_CAP_MAC_ADDR:
			if (blen >= ETH_ALEN && is_valid_ether_addr(b))
				ether_addr_copy(wf->mac_addr, b);
			break;
		case TAG_CAP_PHY_CAP:
			if (blen >= sizeof(struct mtk_cap_phy_cap)) {
				const struct mtk_cap_phy_cap *p =
					(const struct mtk_cap_phy_cap *)b;
				wf->cap_vht = p->vht != 0;
				wf->cap_5g = p->band_5g != 0;
			}
			break;
		case TAG_CAP_MAC_CAP:
			if (blen >= sizeof(struct mtk_cap_mac_cap)) {
				const struct mtk_cap_mac_cap *m =
					(const struct mtk_cap_mac_cap *)b;
				if (m->hw_bssid_num)
					wf->hw_bssid_num = min_t(u8,
								 m->hw_bssid_num,
								 MTK_WIFI_MAX_BSS);
				if (m->wmm_set)
					wf->wmm_set_num = m->wmm_set;
				if (m->wtbl_entry_num)
					wf->wtbl_entry_num = min_t(u8,
								   m->wtbl_entry_num,
								   MTK_WIFI_MAX_WTBL);
			}
			break;
		case TAG_CAP_HOST_STATUS_EMI_OFF:
			if (blen >= 4)
				wf->host_status_emi_off = get_unaligned_le32(b);
			break;
		default:
			break;
		}
		off += sizeof(*el) + blen;
	}

	wf->default_wlan_idx = wf->wtbl_entry_num - 1;
	dev_info(wf->dev,
		 "NIC CapV2: bssid=%u wmm=%u wtbl=%u 5G=%u VHT=%u host_emi_off=0x%x\n",
		 wf->hw_bssid_num, wf->wmm_set_num, wf->wtbl_entry_num,
		 wf->cap_5g, wf->cap_vht, wf->host_status_emi_off);
}

static void mtk_wifi_load_nvram(struct mtk_wifi_dev *wf)
{
	const struct firmware *fw = NULL;

	if (!firmware_request_nowarn(&fw, "mediatek/mt6789/WIFI", wf->dev) ||
	    !firmware_request_nowarn(&fw, "WIFI", wf->dev)) {
		if (fw->size >= MTK_WIFI_NVRAM_SIZE) {
			memcpy(wf->nvram_buf, fw->data, MTK_WIFI_NVRAM_SIZE);
			wf->nvram_loaded = true;
			if (is_valid_ether_addr(wf->nvram_buf +
						MTK_WIFI_NVRAM_MAC_OFF))
				ether_addr_copy(wf->mac_addr,
						wf->nvram_buf +
						MTK_WIFI_NVRAM_MAC_OFF);
			dev_info(wf->dev, "Loaded Wi-Fi NVRAM (%zuB), MAC %pM\n",
				 fw->size, wf->mac_addr);
		}
		release_firmware(fw);
	}

	if (!is_valid_ether_addr(wf->mac_addr)) {
		eth_random_addr(wf->mac_addr);
		dev_info(wf->dev, "Using random Wi-Fi MAC %pM\n", wf->mac_addr);
	}
}

static int mtk_wifi_mcu_set_domain_default(struct mtk_wifi_dev *wf)
{
	struct mtk_cmd_set_domain_info dom = {};

	dom.country_code = cpu_to_le16(('0' << 8) | '0');
	dom.is_passive_scan = 0;
	/* Subband 0: 2.4 GHz ch 1..13 */
	dom.subband[0].band = 1;
	dom.subband[0].ch_span = 1;
	dom.subband[0].first_ch = 1;
	dom.subband[0].num_ch = 13;
	/* Subband 1: 5 GHz UNII-1 (36..48) */
	dom.subband[1].band = 2;
	dom.subband[1].ch_span = 4;
	dom.subband[1].first_ch = 36;
	dom.subband[1].num_ch = 4;
	/* Subband 2: 5 GHz UNII-2A (52..64) */
	dom.subband[2].band = 2;
	dom.subband[2].ch_span = 4;
	dom.subband[2].first_ch = 52;
	dom.subband[2].num_ch = 4;
	/* Subband 3: 5 GHz UNII-2C (100..144) */
	dom.subband[3].band = 2;
	dom.subband[3].ch_span = 4;
	dom.subband[3].first_ch = 100;
	dom.subband[3].num_ch = 12;
	/* Subband 4: 5 GHz UNII-3 (149..165) */
	dom.subband[4].band = 2;
	dom.subband[4].ch_span = 4;
	dom.subband[4].first_ch = 149;
	dom.subband[4].num_ch = 5;
	dom.bw_2g4 = 0;	/* CONFIG_BW_20_40M */
	dom.bw_5g = 0;	/* CONFIG_BW_20_40M (matches OOT ais_fsm.c) */

	return mtk_wifi_mcu_send_cmd(wf, CID_SET_DOMAIN_INFO, true,
				     &dom, sizeof(dom), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_boot_init(struct mtk_wifi_dev *wf)
{
	u8 *cap_buf;
	size_t cap_len = 0;
	struct mtk_cmd_basic_config basic = {};
	struct mtk_cmd_dbdc_setting dbdc = {};
	int ret;

	/* 1. Query NIC Capability V2 (0x8A -> 0xEC) */
	cap_buf = kmalloc(2048, GFP_KERNEL);
	if (!cap_buf)
		return -ENOMEM;

	ret = mtk_wifi_mcu_send_cmd(wf, CID_GET_NIC_CAPABILITY_V2, false,
				    NULL, 0, true, EID_NIC_CAPABILITY_V2,
				    cap_buf, 2048, &cap_len);
	if (!ret)
		mtk_wifi_parse_cap_v2(wf, cap_buf, cap_len);
	else
		dev_warn(wf->dev, "GET_NIC_CAPABILITY_V2 failed (%d), using defaults\n",
			 ret);
	kfree(cap_buf);

	/* 2. Basic Config (0x02): native 802.11 mode for mac80211 */
	basic.native_80211 = 1;
	basic.rx_checksum = 0;
	basic.tx_checksum = 0;
	ret = mtk_wifi_mcu_send_cmd(wf, CID_BASIC_CONFIG, true,
				    &basic, sizeof(basic), false, 0,
				    NULL, 0, NULL);
	if (ret)
		return ret;

	/* 3. Domain Info (0x0F) */
	mtk_wifi_mcu_set_domain_default(wf);

	/* 4. Load factory 2048B NVRAM calibration & MAC, push via 0x48 */
	mtk_wifi_load_nvram(wf);
	if (wf->nvram_loaded) {
		ret = mtk_wifi_mcu_send_cmd(wf, CID_SET_NVRAM_SETTINGS, true,
					    wf->nvram_buf, MTK_WIFI_NVRAM_SIZE,
					    false, 0, NULL, 0, NULL);
		if (ret)
			dev_warn(wf->dev, "SET_NVRAM_SETTINGS failed: %d\n", ret);
	}

	/* 5. Disable DBDC on 1x1 SOC2_1X1 (0x28) */
	dbdc.dbdc_en = 0;
	dbdc.cmd_len = cpu_to_le16(sizeof(dbdc));
	mtk_wifi_mcu_send_cmd(wf, CID_SET_DBDC_PARMS, true, &dbdc, sizeof(dbdc),
			      false, 0, NULL, 0, NULL);

	/* 6. Initial RX filter */
	wf->rx_filter = MTK_RX_FILTER_DIRECTED | MTK_RX_FILTER_MULTICAST |
			MTK_RX_FILTER_ALL_MULTICAST | MTK_RX_FILTER_BROADCAST |
			MTK_RX_FILTER_AUTH | MTK_RX_FILTER_ACTION;
	mtk_wifi_mcu_set_rx_filter(wf, wf->rx_filter);

	return 0;
}

/* =========================================================================
 * Runtime MCU Helpers
 * ========================================================================= */
int mtk_wifi_mcu_set_rx_filter(struct mtk_wifi_dev *wf, u32 filter)
{
	struct mtk_cmd_rx_filter cmd = {
		.filter = cpu_to_le32(filter),
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_SET_RX_FILTER, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

void mtk_wifi_fill_rlm_from_chandef(struct mtk_cmd_bss_rlm_param *rlm,
				    u8 bss_idx,
				    const struct cfg80211_chan_def *chandef)
{
	struct ieee80211_channel *chan;
	u8 pri_ch, s1 = 0;

	memset(rlm, 0, sizeof(*rlm));
	rlm->bss_idx = bss_idx;
	rlm->tx_nss = 1;
	rlm->rx_nss = 1;
	rlm->short_slot = 1;

	if (!chandef || !chandef->chan) {
		rlm->rf_band = 1;
		rlm->primary_ch = 1;
		return;
	}

	chan = chandef->chan;
	pri_ch = chan->hw_value;
	rlm->rf_band = (chan->band == NL80211_BAND_5GHZ) ? 2 : 1;
	rlm->primary_ch = pri_ch;

	switch (chandef->width) {
	case NL80211_CHAN_WIDTH_40:
		rlm->rf_sco = (chandef->center_freq1 > chan->center_freq) ? 1 : 3;
		rlm->ht_op_info1 = (rlm->rf_sco & 0x3) | BIT(2);
		rlm->vht_cw = 0;
		break;
	case NL80211_CHAN_WIDTH_80:
		s1 = ieee80211_frequency_to_channel(chandef->center_freq1);
		rlm->vht_s1 = s1;
		rlm->rf_sco = (((pri_ch - (s1 - 6)) / 4) & 1) ? 3 : 1;
		rlm->ht_op_info1 = (rlm->rf_sco & 0x3) | BIT(2);
		rlm->vht_cw = 1;
		break;
	default:
		rlm->rf_sco = 0;
		rlm->ht_op_info1 = 0;
		rlm->vht_cw = 0;
		break;
	}

	rlm->vht_basic_mcs = cpu_to_le16((chan->band == NL80211_BAND_5GHZ) ?
					 MTK_BASIC_RATE_SET_5G :
					 MTK_BASIC_RATE_SET_2G);
}

int mtk_wifi_mcu_bss_activate(struct mtk_wifi_dev *wf,
			      struct mtk_wifi_vif *mvif, bool active)
{
	struct mtk_cmd_bss_activate_ctrl cmd = {};

	cmd.bss_idx = mvif->bss_idx;
	cmd.active = active ? 1 : 0;
	cmd.net_type = (mvif->vif->type == NL80211_IFTYPE_AP ||
			mvif->vif->p2p) ? MTK_NET_TYPE_P2P : MTK_NET_TYPE_AIS;
	cmd.own_mac_idx = mvif->omac_idx;
	ether_addr_copy(cmd.bss_mac, mvif->vif->addr);
	cmd.bmc_wlan_idx = mvif->bmc_wlan_idx;

	return mtk_wifi_mcu_send_cmd(wf, CID_BSS_ACTIVATE_CTRL, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_set_bss_info(struct mtk_wifi_dev *wf,
			      struct mtk_wifi_vif *mvif,
			      struct ieee80211_bss_conf *info,
			      bool connected)
{
	struct mtk_cmd_set_bss_info cmd = {};
	const struct cfg80211_chan_def *chandef = &wf->hw->conf.chandef;
	bool is_ap = (mvif->vif->type == NL80211_IFTYPE_AP);
	bool is_5g;

	if (info && info->chanreq.oper.chan)
		chandef = &info->chanreq.oper;

	is_5g = chandef->chan && chandef->chan->band == NL80211_BAND_5GHZ;

	cmd.bss_idx = mvif->bss_idx;
	cmd.conn_state = connected ? MTK_MEDIA_CONNECTED : MTK_MEDIA_DISCONNECTED;
	cmd.op_mode = is_ap ? MTK_OP_MODE_AP : MTK_OP_MODE_INFRA;
	if (mvif->vif->cfg.ssid_len > 0 &&
	    mvif->vif->cfg.ssid_len <= sizeof(cmd.ssid)) {
		cmd.ssid_len = mvif->vif->cfg.ssid_len;
		memcpy(cmd.ssid, mvif->vif->cfg.ssid, cmd.ssid_len);
	}
	ether_addr_copy(cmd.bssid, is_ap ? mvif->vif->addr : mvif->bssid);
	cmd.is_qbss = info ? (info->qos ? 1 : 0) : 1;
	cmd.op_rate_set = cpu_to_le16(is_5g ? MTK_RATE_SET_5G :
					      MTK_RATE_SET_2G);
	cmd.basic_rate_set = cpu_to_le16(is_5g ? MTK_BASIC_RATE_SET_5G :
						 MTK_BASIC_RATE_SET_2G);
	cmd.ap_sta_rec_idx = is_ap ? 0xFF : mvif->ap_sta_idx;
	cmd.default_fixed_rate = cpu_to_le16(is_5g ? TXD_RATE_OFDM_6M :
						     TXD_RATE_CCK_1M);
	cmd.non_ht_basic_phy = is_5g ? 3 : 1;
	if (info && (info->assoc_capability & WLAN_CAPABILITY_PRIVACY)) {
		cmd.auth_mode = MTK_AUTH_MODE_WPA2_PSK;
		cmd.enc_status = MTK_ENC_STATUS_CCMP;
	} else {
		cmd.auth_mode = MTK_AUTH_MODE_OPEN;
		cmd.enc_status = MTK_ENC_STATUS_DISABLED;
	}
	cmd.phy_type_set = is_5g ?
		(MTK_PHY_TYPE_BIT_OFDM | MTK_PHY_TYPE_BIT_HT |
		 (wf->cap_vht && mtk_wifi_vht_enable ? MTK_PHY_TYPE_BIT_VHT : 0)) :
		(MTK_PHY_TYPE_BIT_HR_DSSS | MTK_PHY_TYPE_BIT_ERP |
		 MTK_PHY_TYPE_BIT_HT);
	cmd.is_ap_mode = is_ap ? 1 : 0;
	cmd.bmc_wlan_idx = mvif->bmc_wlan_idx;
	cmd.disconnect_detect_th = 20;
	mtk_wifi_fill_rlm_from_chandef(&cmd.rlm, mvif->bss_idx, chandef);
	if (info) {
		cmd.rlm.erp_protect = info->use_cts_prot ? 1 : 0;
		cmd.rlm.short_preamble = info->use_short_preamble ? 1 : 0;
		cmd.rlm.short_slot = info->use_short_slot ? 1 : 0;
		cmd.rlm.ht_protect = info->ht_operation_mode & 0x3;
	}
	cmd.dbdc_band = MTK_DBDC_BAND_AUTO;
	cmd.wmm_set = mvif->wmm_set;
	cmd.nss = 1;

	return mtk_wifi_mcu_send_cmd(wf, CID_SET_BSS_INFO, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_update_sta(struct mtk_wifi_dev *wf,
			    struct mtk_wifi_vif *mvif,
			    struct mtk_wifi_sta *msta,
			    struct ieee80211_sta *sta, u8 sta_state)
{
	struct mtk_cmd_update_sta_record cmd = {};
	const struct cfg80211_chan_def *chandef = &wf->hw->conf.chandef;
	bool is_ap_vif = (mvif->vif->type == NL80211_IFTYPE_AP);
	bool is_5g;
	int ret;

	if (mvif->vif->bss_conf.chanreq.oper.chan)
		chandef = &mvif->vif->bss_conf.chanreq.oper;

	is_5g = chandef->chan && chandef->chan->band == NL80211_BAND_5GHZ;

	cmd.sta_idx = msta->sta_idx;
	cmd.sta_type = is_ap_vif ? MTK_STA_TYPE_LEGACY_CLIENT :
				   MTK_STA_TYPE_LEGACY_AP;
	ether_addr_copy(cmd.mac_addr, sta->addr);
	cmd.assoc_id = cpu_to_le16(sta->aid);
	cmd.listen_interval = cpu_to_le16(10);
	cmd.bss_idx = mvif->bss_idx;
	cmd.desired_phy_type_set = is_5g ?
		(MTK_PHY_TYPE_BIT_OFDM | MTK_PHY_TYPE_BIT_HT) :
		(MTK_PHY_TYPE_BIT_HR_DSSS | MTK_PHY_TYPE_BIT_ERP |
		 MTK_PHY_TYPE_BIT_HT);
	cmd.desired_non_ht_rate_set = cpu_to_le16(is_5g ? MTK_RATE_SET_5G :
							  MTK_RATE_SET_2G);
	cmd.bss_basic_rate_set = cpu_to_le16(is_5g ? MTK_BASIC_RATE_SET_5G :
						     MTK_BASIC_RATE_SET_2G);
	cmd.is_qos = sta->wme ? 1 : 0;
	cmd.sta_state = sta_state;
	cmd.version = 0;
	cmd.rcpi = 140;
	cmd.need_resp = 1;
	cmd.wlan_idx = msta->wlan_idx;
	cmd.bmc_wlan_idx = 0xFF; /* WTBL_RESERVED_ENTRY */
	cmd.rts_policy = 3; /* RTS_POLICY_LEGACY */
	cmd.default_fixed_rate = cpu_to_le16(is_5g ? TXD_RATE_OFDM_6M :
						     TXD_RATE_CCK_1M);
	cmd.pfmu_id = cpu_to_le16(0xFFFF);

	if (sta->deflink.ht_cap.ht_supported) {
		cmd.ht_cap_info = cpu_to_le16(sta->deflink.ht_cap.cap);
		cmd.ampdu_param = (sta->deflink.ht_cap.ampdu_factor & 0x3) |
				  ((sta->deflink.ht_cap.ampdu_density & 0x7) << 2);
		cmd.mcs_set = sta->deflink.ht_cap.mcs.rx_mask[0];
		memcpy(cmd.rx_mcs_bitmask, sta->deflink.ht_cap.mcs.rx_mask, 10);
		cmd.rx_highest_rate = sta->deflink.ht_cap.mcs.rx_highest;
		cmd.tx_ampdu = (sta_state == MTK_STA_STATE_3) ? 1 : 0;
		cmd.rx_ampdu = (sta_state == MTK_STA_STATE_3) ? 1 : 0;
		cmd.tx_ba_size = 64;
		cmd.rx_ba_size = 64;
	}

	if (sta->deflink.vht_cap.vht_supported && mtk_wifi_vht_enable) {
		u32 vht_cap = sta->deflink.vht_cap.cap;

		/* Mask peer VHT caps to SOC2_1X1 1x1 80 MHz capabilities */
		vht_cap &= ~(IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_MASK |
			     IEEE80211_VHT_CAP_SHORT_GI_160 |
			     IEEE80211_VHT_CAP_TXSTBC |
			     IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
			     IEEE80211_VHT_CAP_MU_BEAMFORMER_CAPABLE |
			     IEEE80211_VHT_CAP_EXT_NSS_BW_MASK);
		cmd.desired_phy_type_set |= MTK_PHY_TYPE_BIT_VHT;
		cmd.vht_cap_info = cpu_to_le32(vht_cap);
		cmd.vht_rx_mcs_map = sta->deflink.vht_cap.vht_mcs.rx_mcs_map;
		cmd.vht_rx_highest_rate = sta->deflink.vht_cap.vht_mcs.rx_highest;
		cmd.vht_tx_mcs_map = sta->deflink.vht_cap.vht_mcs.tx_mcs_map;
		cmd.vht_tx_highest_rate = sta->deflink.vht_cap.vht_mcs.tx_highest;
	}

	reinit_completion(&wf->sta_act_comp);
	ret = mtk_wifi_mcu_send_cmd(wf, CID_UPDATE_STA_RECORD, true,
				    &cmd, sizeof(cmd), false, 0,
				    NULL, 0, NULL);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&wf->sta_act_comp,
					 msecs_to_jiffies(1000)))
		dev_warn(wf->dev, "Timeout waiting for ACTIVATE_STA_REC (sta=%pM)\n",
			 sta->addr);

	return 0;
}

int mtk_wifi_mcu_remove_sta(struct mtk_wifi_dev *wf, u8 action,
			    u8 sta_idx, u8 bss_idx)
{
	struct mtk_cmd_remove_sta_record cmd = {
		.action_type = action,
		.sta_idx = sta_idx,
		.bss_idx = bss_idx,
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_REMOVE_STA_RECORD, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_ch_privilege(struct mtk_wifi_dev *wf, u8 bss_idx,
			      struct cfg80211_chan_def *chandef,
			      u8 req_type, u32 dur_ms, u8 *token_out)
{
	struct mtk_cmd_ch_privilege cmd = {};
	struct mtk_cmd_bss_rlm_param rlm;
	u8 token;
	int ret;

	mtk_wifi_fill_rlm_from_chandef(&rlm, bss_idx, chandef);
	token = (u8)atomic_inc_return(&wf->mcu_seq);
	if (!token)
		token = 1;

	cmd.bss_idx = bss_idx;
	cmd.token_id = token;
	cmd.action = MTK_CH_PRIV_ACT_REQ;
	cmd.primary_ch = rlm.primary_ch;
	cmd.rf_sco = rlm.rf_sco;
	cmd.rf_band = rlm.rf_band;
	cmd.rf_ch_width = rlm.vht_cw;
	cmd.rf_s1 = rlm.vht_s1;
	cmd.rf_s2 = rlm.vht_s2;
	cmd.req_type = req_type;
	cmd.dbdc_band = MTK_DBDC_BAND_AUTO;
	cmd.max_interval_ms = cpu_to_le32(dur_ms ?: 5000);

	reinit_completion(&wf->ch_priv_comp);
	WRITE_ONCE(wf->ch_priv_wait_token, token);
	wf->ch_priv_status = -1;

	ret = mtk_wifi_mcu_send_cmd(wf, CID_CH_PRIVILEGE, true,
				    &cmd, sizeof(cmd), false, 0,
				    NULL, 0, NULL);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&wf->ch_priv_comp,
					 msecs_to_jiffies(2000))) {
		dev_warn(wf->dev, "CH_PRIVILEGE grant timeout (ch=%u)\n",
			 rlm.primary_ch);
		return -ETIMEDOUT;
	}
	if (wf->ch_priv_status != 0)
		return -EBUSY;

	if (token_out)
		*token_out = token;
	return 0;
}

int mtk_wifi_mcu_ch_privilege_abort(struct mtk_wifi_dev *wf, u8 bss_idx,
				    u8 token)
{
	struct mtk_cmd_ch_privilege cmd = {
		.bss_idx = bss_idx,
		.token_id = token,
		.action = MTK_CH_PRIV_ACT_ABORT,
		.dbdc_band = MTK_DBDC_BAND_AUTO,
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_CH_PRIVILEGE, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_pm_bss_connected(struct mtk_wifi_dev *wf,
				  struct mtk_wifi_vif *mvif,
				  struct ieee80211_bss_conf *info)
{
	struct mtk_cmd_pm_bss_connected cmd = {
		.bss_idx = mvif->bss_idx,
		.dtim_period = info->dtim_period ?: 1,
		.assoc_id = cpu_to_le16(mvif->vif->cfg.aid),
		.beacon_interval = cpu_to_le16(info->beacon_int ?: 100),
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_PM_BSS_CONNECTED, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_pm_bss_created(struct mtk_wifi_dev *wf,
				struct mtk_wifi_vif *mvif,
				struct ieee80211_bss_conf *info)
{
	struct mtk_cmd_pm_bss_created cmd = {
		.bss_idx = mvif->bss_idx,
		.dtim_period = info->dtim_period ?: 1,
		.beacon_interval = cpu_to_le16(info->beacon_int ?: 100),
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_PM_BSS_CREATED, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_pm_bss_abort(struct mtk_wifi_dev *wf, u8 bss_idx)
{
	struct mtk_cmd_pm_bss_abort cmd = { .bss_idx = bss_idx };

	return mtk_wifi_mcu_send_cmd(wf, CID_PM_BSS_ABORT, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_update_wmm(struct mtk_wifi_dev *wf, struct mtk_wifi_vif *mvif)
{
	struct mtk_cmd_update_wmm_parms cmd = {};

	memcpy(cmd.ac, mvif->wmm, sizeof(cmd.ac));
	cmd.bss_idx = mvif->bss_idx;
	cmd.is_qbss = 1;
	cmd.wmm_set = mvif->wmm_set;

	return mtk_wifi_mcu_send_cmd(wf, CID_UPDATE_WMM_PARMS, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_update_beacon(struct mtk_wifi_dev *wf,
			       struct mtk_wifi_vif *mvif,
			       struct sk_buff *bcn)
{
	struct mtk_cmd_beacon_update *cmd;
	struct ieee80211_mgmt *mgmt;
	const u8 *ies;
	size_t ie_len;
	int ret;

	if (!bcn || bcn->len < offsetof(struct ieee80211_mgmt, u.beacon.variable))
		return -EINVAL;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	mgmt = (struct ieee80211_mgmt *)bcn->data;
	ies = mgmt->u.beacon.variable;
	ie_len = bcn->len - offsetof(struct ieee80211_mgmt, u.beacon.variable);
	if (ie_len > sizeof(cmd->ie))
		ie_len = sizeof(cmd->ie);

	/* CRITICAL: UPDATE_ALL takes tagged IEs ONLY (36B MAC+fixed stripped) */
	cmd->update_method = MTK_BCN_UPD_ALL;
	cmd->bss_idx = mvif->bss_idx;
	cmd->capability = mgmt->u.beacon.capab_info;
	cmd->ie_len = cpu_to_le16(ie_len);
	memcpy(cmd->ie, ies, ie_len);

	ret = mtk_wifi_mcu_send_cmd(wf, CID_UPDATE_BEACON_CONTENT, true,
				    cmd, 8 + ie_len, false, 0,
				    NULL, 0, NULL);
	kfree(cmd);
	return ret;
}

int mtk_wifi_mcu_set_key(struct mtk_wifi_dev *wf, enum set_key_cmd key_cmd,
			 struct mtk_wifi_vif *mvif, struct mtk_wifi_sta *msta,
			 struct ieee80211_key_conf *key)
{
	struct mtk_cmd_key cmd = {};
	bool is_ap = (mvif->vif->type == NL80211_IFTYPE_AP);
	bool is_bip = false;
	u8 alg;
	int ret;

	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_WEP40:
		alg = MTK_CIPHER_WEP40;
		break;
	case WLAN_CIPHER_SUITE_WEP104:
		alg = MTK_CIPHER_WEP104;
		break;
	case WLAN_CIPHER_SUITE_TKIP:
		alg = MTK_CIPHER_TKIP;
		break;
	case WLAN_CIPHER_SUITE_CCMP:
		alg = MTK_CIPHER_CCMP;
		break;
	case WLAN_CIPHER_SUITE_CCMP_256:
		alg = MTK_CIPHER_CCMP_256;
		break;
	case WLAN_CIPHER_SUITE_GCMP:
		alg = MTK_CIPHER_GCMP_128;
		break;
	case WLAN_CIPHER_SUITE_GCMP_256:
		alg = MTK_CIPHER_GCMP_256;
		break;
	case WLAN_CIPHER_SUITE_AES_CMAC:
		alg = MTK_CIPHER_BIP;
		is_bip = true;
		break;
	default:
		return -EOPNOTSUPP;
	}

	cmd.add_remove = (key_cmd == SET_KEY) ? 1 : 0;
	cmd.key_type = (key->flags & IEEE80211_KEY_FLAG_PAIRWISE) ? 1 : 0;
	cmd.tx_key = (cmd.key_type || is_ap || alg == MTK_CIPHER_WEP40 ||
		      alg == MTK_CIPHER_WEP104) ? 1 : 0;
	cmd.is_authenticator = is_ap ? 1 : 0;
	cmd.bss_idx = mvif->bss_idx;
	cmd.alg_id = alg;

	if (is_bip) {
		/* Firmware reserves WTBL 0..3 for BIP and remaps key ID 4/5 -> 3 */
		cmd.key_id = 3;
		cmd.wlan_idx = mvif->bss_idx;
		cmd.mgmt_protection = 1;
		eth_broadcast_addr(cmd.peer_addr);
	} else if (cmd.key_type && msta) {
		cmd.key_id = key->keyidx;
		cmd.wlan_idx = msta->wlan_idx;
		cmd.mgmt_protection = msta->sta->mfp ? 1 : 0;
		ether_addr_copy(cmd.peer_addr, msta->sta->addr);
	} else {
		cmd.key_id = key->keyidx;
		cmd.wlan_idx = mvif->bmc_wlan_idx;
		if (!is_ap && is_valid_ether_addr(mvif->bssid))
			ether_addr_copy(cmd.peer_addr, mvif->bssid);
		else
			eth_broadcast_addr(cmd.peer_addr);
	}

	cmd.key_len = min_t(u8, key->keylen, sizeof(cmd.key_material));
	if (key_cmd == SET_KEY) {
		memcpy(cmd.key_material, key->key, cmd.key_len);
		if (alg == MTK_CIPHER_TKIP && key->keylen == 32 && !is_ap) {
			/* Swap TX/RX MIC halves for STA role */
			memcpy(cmd.key_material + 16, key->key + 24, 8);
			memcpy(cmd.key_material + 24, key->key + 16, 8);
		}
	}

	if (cmd.add_remove && cmd.key_type)
		reinit_completion(&wf->pkey_comp);

	ret = mtk_wifi_mcu_send_cmd(wf, CID_ADD_REMOVE_KEY, true,
				    &cmd, sizeof(cmd), false, 0,
				    NULL, 0, NULL);
	if (!ret && cmd.add_remove && cmd.key_type) {
		if (!wait_for_completion_timeout(&wf->pkey_comp,
						 msecs_to_jiffies(500)))
			dev_warn(wf->dev, "Timeout waiting for ADD_PKEY_DONE (wlan_idx=%u)\n",
				 cmd.wlan_idx);
	}

	return ret;
}

int mtk_wifi_mcu_scan_start(struct mtk_wifi_dev *wf, struct mtk_wifi_vif *mvif,
			    struct cfg80211_scan_request *req)
{
	struct mtk_cmd_scan_req_v2 *cmd;
	int i, ret;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	wf->scan_seq++;
	if (!wf->scan_seq)
		wf->scan_seq = 1;

	cmd->seq_num = wf->scan_seq;
	cmd->bss_idx = mvif->bss_idx;
	cmd->scan_type = req->n_ssids ? 1 : 0;
	cmd->ssid_type = req->n_ssids ? BIT(2) : BIT(0);
	cmd->num_probe_req = req->n_ssids ? 2 : 0;
	cmd->version = 1;
	cmd->ch_type = 4; /* SPECIFIED */
	eth_broadcast_addr(cmd->bssid);

	for (i = 0; i < req->n_ssids && i < 10; i++) {
		struct mtk_param_ssid *dst = (i < 4) ? &cmd->ssid[i] :
						       &cmd->ssid_ext[i - 4];

		if (req->ssids[i].ssid_len == 0)
			cmd->ssid_type |= BIT(0); /* wildcard */
		dst->ssid_len = cpu_to_le32(min_t(u32, req->ssids[i].ssid_len,
						  IEEE80211_MAX_SSID_LEN));
		memcpy(dst->ssid, req->ssids[i].ssid,
		       le32_to_cpu(dst->ssid_len));
		if (i < 4)
			cmd->ssid_num++;
		else
			cmd->ssid_ext_num++;
	}

	for (i = 0; i < req->n_channels && i < 64; i++) {
		struct ieee80211_channel *ch = req->channels[i];
		struct mtk_channel_info *dst = (i < 32) ? &cmd->ch_list[i] :
							  &cmd->ch_list_ext[i - 32];

		dst->band = (ch->band == NL80211_BAND_5GHZ) ? 2 : 1;
		dst->ch_num = ch->hw_value;
		if (i < 32)
			cmd->ch_list_num++;
		else
			cmd->ch_list_ext_num++;
	}

	if (req->ie_len > 0) {
		size_t ilen = min_t(size_t, req->ie_len, sizeof(cmd->ie));

		cmd->ie_len = cpu_to_le16(ilen);
		memcpy(cmd->ie, req->ie, ilen);
	}

	if (req->flags & NL80211_SCAN_FLAG_RANDOM_ADDR) {
		cmd->scn_func_mask |= BIT(0);
		ether_addr_copy(cmd->random_mac, req->mac_addr);
	}

	wf->scanning = true;
	ret = mtk_wifi_mcu_send_cmd(wf, CID_SCAN_REQ_V2, true,
				    cmd, sizeof(*cmd), false, 0,
				    NULL, 0, NULL);
	if (ret)
		wf->scanning = false;

	kfree(cmd);
	return ret;
}

int mtk_wifi_mcu_scan_cancel(struct mtk_wifi_dev *wf)
{
	struct mtk_cmd_scan_cancel cmd = {
		.seq_num = wf->scan_seq,
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_SCAN_CANCEL, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_set_ps_profile(struct mtk_wifi_dev *wf, u8 bss_idx, u8 profile)
{
	struct mtk_cmd_ps_profile cmd = {
		.bss_idx = bss_idx,
		.ps_profile = profile,
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_POWER_SAVE_MODE, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_set_suspend(struct mtk_wifi_dev *wf, u8 bss_idx, bool suspend)
{
	struct mtk_cmd_suspend_mode cmd = {
		.bss_idx = bss_idx,
		.enable = suspend ? 1 : 0,
		.mdtim = suspend ? 1 : 0,
	};

	return mtk_wifi_mcu_send_cmd(wf, CID_SET_SUSPEND_MODE, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}

int mtk_wifi_mcu_set_wowlan(struct mtk_wifi_dev *wf,
			    struct cfg80211_wowlan *wow, bool start)
{
	struct mtk_cmd_wowlan_param *cmd;
	int ret;

	cmd = kzalloc(sizeof(*cmd), GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	cmd->cmd = start ? MTK_WOW_REQ_START : MTK_WOW_REQ_STOP;
	if (start && wow) {
		cmd->detect_type = MTK_WOW_DETECT_PHONE_SUSPEND;
		cmd->filter_flag = cpu_to_le16(MTK_WOW_FF_DROP_ALL |
					       MTK_WOW_FF_ALLOW_1X |
					       MTK_WOW_FF_ALLOW_ARP_REQ2ME);
		if (wow->magic_pkt) {
			cmd->detect_type |= MTK_WOW_DETECT_MAGIC;
			cmd->filter_flag |= cpu_to_le16(MTK_WOW_FF_MAGIC);
		}
		if (wow->disconnect)
			cmd->detect_type |= MTK_WOW_DETECT_DISASSOC |
					    MTK_WOW_DETECT_BCN_LOST;
	}

	ret = mtk_wifi_mcu_send_cmd(wf, CID_SET_WOWLAN, true,
				    cmd, sizeof(*cmd), false, 0,
				    NULL, 0, NULL);
	kfree(cmd);
	return ret;
}

int mtk_wifi_mcu_power_off(struct mtk_wifi_dev *wf)
{
	struct mtk_cmd_nic_power_ctrl cmd = { .power_mode = 1 };

	return mtk_wifi_mcu_send_cmd(wf, CID_NIC_POWER_CTRL, true,
				     &cmd, sizeof(cmd), false, 0,
				     NULL, 0, NULL);
}
