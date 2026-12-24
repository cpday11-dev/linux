// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (SOC2_2) In-Tree mac80211 Wi-Fi Driver
 *
 * Implements standard Linux mac80211 operations (STA, AP, P2P, Monitor),
 * dual-band 2.4/5 GHz HT/VHT80 support, WPA2/WPA3-SAE/PMF hardware crypto,
 * automatic CONNSYS bring-up & whole-chip reset recovery, and WoWLAN-gated
 * s2idle deep standby.
 */

#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "mtk_wifi.h"

bool mtk_wifi_vht_enable;
module_param_named(vht_enable, mtk_wifi_vht_enable, bool, 0444);
MODULE_PARM_DESC(vht_enable, "Enable experimental 5 GHz VHT80 support (default: false; 5 GHz HT40 active)");

/* =========================================================================
 * 2.4 GHz & 5 GHz Channel / Rate Tables (1x1 HT20/40 + VHT80)
 * ========================================================================= */
#define CHAN2G(_ch, _freq) { \
	.band = NL80211_BAND_2GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 20, \
}

#define CHAN5G(_ch, _freq) { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 20, \
}

static const struct ieee80211_channel mtk_wifi_ch_2g[] = {
	CHAN2G(1, 2412), CHAN2G(2, 2417), CHAN2G(3, 2422), CHAN2G(4, 2427),
	CHAN2G(5, 2432), CHAN2G(6, 2437), CHAN2G(7, 2442), CHAN2G(8, 2447),
	CHAN2G(9, 2452), CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472), CHAN2G(14, 2484),
};

static const struct ieee80211_channel mtk_wifi_ch_5g[] = {
	CHAN5G(36, 5180), CHAN5G(40, 5200), CHAN5G(44, 5220), CHAN5G(48, 5240),
	CHAN5G(52, 5260), CHAN5G(56, 5280), CHAN5G(60, 5300), CHAN5G(64, 5320),
	CHAN5G(100, 5500), CHAN5G(104, 5520), CHAN5G(108, 5540), CHAN5G(112, 5560),
	CHAN5G(116, 5580), CHAN5G(120, 5600), CHAN5G(124, 5620), CHAN5G(128, 5640),
	CHAN5G(132, 5660), CHAN5G(136, 5680), CHAN5G(140, 5700), CHAN5G(144, 5720),
	CHAN5G(149, 5745), CHAN5G(153, 5765), CHAN5G(157, 5785), CHAN5G(161, 5805),
	CHAN5G(165, 5825),
};

static struct ieee80211_rate mtk_wifi_rates[] = {
	{ .bitrate = 10,  .hw_value = 0x00 },
	{ .bitrate = 20,  .hw_value = 0x01, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 55,  .hw_value = 0x02, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 110, .hw_value = 0x03, .flags = IEEE80211_RATE_SHORT_PREAMBLE },
	{ .bitrate = 60,  .hw_value = 0x0B },
	{ .bitrate = 90,  .hw_value = 0x0F },
	{ .bitrate = 120, .hw_value = 0x0A },
	{ .bitrate = 180, .hw_value = 0x0E },
	{ .bitrate = 240, .hw_value = 0x09 },
	{ .bitrate = 360, .hw_value = 0x0D },
	{ .bitrate = 480, .hw_value = 0x08 },
	{ .bitrate = 540, .hw_value = 0x0C },
};

static const u32 mtk_wifi_ciphers[] = {
	WLAN_CIPHER_SUITE_WEP40,
	WLAN_CIPHER_SUITE_WEP104,
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_CCMP_256,
	WLAN_CIPHER_SUITE_GCMP,
	WLAN_CIPHER_SUITE_GCMP_256,
	WLAN_CIPHER_SUITE_AES_CMAC,
};

#ifdef CONFIG_PM
static const struct wiphy_wowlan_support mtk_wifi_wowlan_support = {
	.flags = WIPHY_WOWLAN_MAGIC_PKT | WIPHY_WOWLAN_DISCONNECT,
};
#endif

/* =========================================================================
 * WTBL & BSS Resource Allocators (WTBL 0..3 hard-reserved for BIP/IGTK!)
 * ========================================================================= */
static int mtk_wifi_alloc_wtbl(struct mtk_wifi_dev *wf)
{
	int max_idx = wf->wtbl_entry_num ? (wf->wtbl_entry_num - 1) :
					   (MTK_WIFI_MAX_WTBL - 1);
	int idx;

	for (idx = MTK_WIFI_WTBL_BIP_RESERVE; idx < max_idx; idx++) {
		if (!test_and_set_bit(idx, &wf->wtbl_bitmap))
			return idx;
	}
	return -ENOSPC;
}

static void mtk_wifi_free_wtbl(struct mtk_wifi_dev *wf, u8 idx)
{
	if (idx >= MTK_WIFI_WTBL_BIP_RESERVE && idx < MTK_WIFI_MAX_WTBL) {
		wf->wtbl_stas[idx] = NULL;
		clear_bit(idx, &wf->wtbl_bitmap);
	}
}

static void mtk_wifi_init_default_wmm(struct mtk_wifi_vif *mvif)
{
	static const struct mtk_ac_que_parms defaults[4] = {
		/* BE */ { .cw_min = cpu_to_le16(15), .cw_max = cpu_to_le16(1023), .txop_limit = 0, .aifsn = cpu_to_le16(3) },
		/* BK */ { .cw_min = cpu_to_le16(15), .cw_max = cpu_to_le16(1023), .txop_limit = 0, .aifsn = cpu_to_le16(7) },
		/* VI */ { .cw_min = cpu_to_le16(7),  .cw_max = cpu_to_le16(15),   .txop_limit = cpu_to_le16(94), .aifsn = cpu_to_le16(2) },
		/* VO */ { .cw_min = cpu_to_le16(3),  .cw_max = cpu_to_le16(7),    .txop_limit = cpu_to_le16(47), .aifsn = cpu_to_le16(2) },
	};

	memcpy(mvif->wmm, defaults, sizeof(defaults));
}

/* =========================================================================
 * mac80211 Operations (Linux 7.4 Signatures)
 * ========================================================================= */
static void mtk_wifi_ops_tx(struct ieee80211_hw *hw,
			    struct ieee80211_tx_control *control,
			    struct sk_buff *skb)
{
	struct mtk_wifi_dev *wf = hw->priv;

	mtk_wifi_tx_frame(wf, control ? control->sta : NULL, skb);
}

static int mtk_wifi_ops_start(struct ieee80211_hw *hw)
{
	struct mtk_wifi_dev *wf = hw->priv;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return -ENODEV;

	wf->hw_started = true;
	ieee80211_wake_queues(hw);
	return 0;
}

static void mtk_wifi_ops_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mtk_wifi_dev *wf = hw->priv;

	cancel_delayed_work_sync(&wf->roc_work);

	guard(mutex)(&wf->state_lock);
	if (wf->scanning && wf->fw_running) {
		mtk_wifi_mcu_scan_cancel(wf);
		wf->scanning = false;
	}
	wf->hw_started = false;
}

static int mtk_wifi_ops_add_interface(struct ieee80211_hw *hw,
				      struct ieee80211_vif *vif)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	int bss_idx, bmc_idx, ret;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return -ENODEV;

	bss_idx = find_first_zero_bit(&wf->bss_bitmap, wf->hw_bssid_num);
	if (bss_idx >= wf->hw_bssid_num)
		return -ENOSPC;

	bmc_idx = mtk_wifi_alloc_wtbl(wf);
	if (bmc_idx < 0)
		return bmc_idx;

	memset(mvif, 0, sizeof(*mvif));
	mvif->vif = vif;
	mvif->bss_idx = bss_idx;
	mvif->omac_idx = bss_idx;
	mvif->bmc_wlan_idx = bmc_idx;
	mvif->wmm_set = bss_idx % max_t(u8, wf->wmm_set_num, 1);
	mvif->ap_sta_idx = 0xFF;
	mtk_wifi_init_default_wmm(mvif);

	vif->cab_queue = IEEE80211_AC_BE;
	for (int i = 0; i < IEEE80211_NUM_ACS; i++)
		vif->hw_queue[i] = i;

	ret = mtk_wifi_mcu_bss_activate(wf, mvif, true);
	if (ret) {
		mtk_wifi_free_wtbl(wf, bmc_idx);
		return ret;
	}

	mvif->active = true;
	set_bit(bss_idx, &wf->bss_bitmap);
	wf->vifs[bss_idx] = mvif;
	return 0;
}

static void mtk_wifi_ops_remove_interface(struct ieee80211_hw *hw,
					  struct ieee80211_vif *vif)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (!mvif->active)
		return;

	if (wf->fw_running) {
		if (mvif->ch_priv_active) {
			mtk_wifi_mcu_ch_privilege_abort(wf, mvif->bss_idx,
							mvif->ch_priv_token);
			mvif->ch_priv_active = false;
		}
		if (mvif->connected) {
			mtk_wifi_mcu_pm_bss_abort(wf, mvif->bss_idx);
			mtk_wifi_mcu_set_bss_info(wf, mvif, &vif->bss_conf,
						  false);
			mvif->connected = false;
		}
		mtk_wifi_mcu_remove_sta(wf, MTK_STA_REC_ACT_BSS, 0,
					mvif->bss_idx);
		mtk_wifi_mcu_bss_activate(wf, mvif, false);
	}

	wf->vifs[mvif->bss_idx] = NULL;
	clear_bit(mvif->bss_idx, &wf->bss_bitmap);
	mtk_wifi_free_wtbl(wf, mvif->bmc_wlan_idx);
	mvif->active = false;
}

static int mtk_wifi_ops_change_interface(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 enum nl80211_iftype new_type,
					 bool p2p)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return -ENODEV;

	if (mvif->active)
		mtk_wifi_mcu_bss_activate(wf, mvif, false);

	vif->type = new_type;
	vif->p2p = p2p;

	return mtk_wifi_mcu_bss_activate(wf, mvif, true);
}

static int mtk_wifi_ops_config(struct ieee80211_hw *hw, int radio_idx,
			       u32 changed)
{
	struct mtk_wifi_dev *wf = hw->priv;
	int i;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return 0;

	if (changed & IEEE80211_CONF_CHANGE_PS) {
		u8 prof = (hw->conf.flags & IEEE80211_CONF_PS) ? 2 : 0;

		for (i = 0; i < MTK_WIFI_MAX_BSS; i++) {
			if (wf->vifs[i] && wf->vifs[i]->connected)
				mtk_wifi_mcu_set_ps_profile(wf, i, prof);
		}
	}

	if (changed & IEEE80211_CONF_CHANGE_MONITOR) {
		struct mtk_cmd_monitor_set mon = {};
		struct mtk_cmd_bss_rlm_param rlm;

		mtk_wifi_fill_rlm_from_chandef(&rlm, 0, &hw->conf.chandef);
		mon.enable = (hw->conf.flags & IEEE80211_CONF_MONITOR) ? 1 : 0;
		mon.band = rlm.rf_band;
		mon.pri_ch = rlm.primary_ch;
		mon.sco = rlm.rf_sco;
		mon.ch_width = rlm.vht_cw;
		mon.ch_s1 = rlm.vht_s1;
		mon.ch_s2 = rlm.vht_s2;
		mtk_wifi_mcu_send_cmd(wf, CID_SET_MONITOR, true,
				      &mon, sizeof(mon), false, 0,
				      NULL, 0, NULL);
	}

	return 0;
}

static void mtk_wifi_ops_configure_filter(struct ieee80211_hw *hw,
					  unsigned int changed_flags,
					  unsigned int *total_flags,
					  u64 multicast)
{
	struct mtk_wifi_dev *wf = hw->priv;
	u32 filter = MTK_RX_FILTER_DIRECTED | MTK_RX_FILTER_BROADCAST |
		     MTK_RX_FILTER_MULTICAST | MTK_RX_FILTER_AUTH |
		     MTK_RX_FILTER_ACTION;

	*total_flags &= FIF_ALLMULTI | FIF_OTHER_BSS | FIF_PROBE_REQ |
			FIF_BCN_PRBRESP_PROMISC;

	if (*total_flags & FIF_ALLMULTI)
		filter |= MTK_RX_FILTER_ALL_MULTICAST;
	if (*total_flags & FIF_OTHER_BSS)
		filter |= MTK_RX_FILTER_PROMISCUOUS;
	if (*total_flags & FIF_PROBE_REQ)
		filter |= MTK_RX_FILTER_PROBE_REQ | MTK_RX_FILTER_ASSOC_REQ;

	wf->rx_filter = filter;
	if (wf->fw_running)
		mtk_wifi_mcu_set_rx_filter(wf, filter);
}

static void mtk_wifi_ops_mgd_prepare_tx(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif,
					struct ieee80211_prep_tx_info *info)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	struct cfg80211_chan_def chandef = wf->hw->conf.chandef;
	u32 dur = info->duration ? jiffies_to_msecs(info->duration) : 5000;

	if (vif->bss_conf.chanreq.oper.chan)
		chandef = vif->bss_conf.chanreq.oper;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running || !mvif->active)
		return;

	if (mvif->ch_priv_active) {
		mtk_wifi_mcu_ch_privilege_abort(wf, mvif->bss_idx,
						mvif->ch_priv_token);
		mvif->ch_priv_active = false;
	}

	if (!mtk_wifi_mcu_ch_privilege(wf, mvif->bss_idx, &chandef,
				       MTK_CH_PRIV_REQ_JOIN,
				       max_t(u32, dur, 2000),
				       &mvif->ch_priv_token))
		mvif->ch_priv_active = true;
}

static void mtk_wifi_ops_mgd_complete_tx(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 struct ieee80211_prep_tx_info *info)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (wf->fw_running && mvif->ch_priv_active && info->success &&
	    mvif->connected) {
		mtk_wifi_mcu_ch_privilege_abort(wf, mvif->bss_idx,
						mvif->ch_priv_token);
		mvif->ch_priv_active = false;
	}
}

static void mtk_wifi_sync_sta_assoc(struct mtk_wifi_dev *wf,
				    struct mtk_wifi_vif *mvif,
				    struct ieee80211_bss_conf *info)
{
	if (mvif->vif->cfg.assoc) {
		struct mtk_wifi_sta *ap_msta = NULL;

		ether_addr_copy(mvif->bssid, info->bssid);
		mtk_wifi_mcu_update_wmm(wf, mvif);
		mtk_wifi_mcu_set_bss_info(wf, mvif, info, true);
		if (mvif->ap_sta_idx < MTK_WIFI_MAX_WTBL)
			ap_msta = wf->wtbl_stas[mvif->ap_sta_idx];
		if (ap_msta && ap_msta->valid && ap_msta->sta)
			mtk_wifi_mcu_update_sta(wf, mvif, ap_msta, ap_msta->sta,
						MTK_STA_STATE_3);
		mtk_wifi_mcu_pm_bss_connected(wf, mvif, info);
		if (mvif->ch_priv_active) {
			mtk_wifi_mcu_ch_privilege_abort(wf, mvif->bss_idx,
							mvif->ch_priv_token);
			mvif->ch_priv_active = false;
		}
		mvif->connected = true;
	} else if (mvif->connected) {
		mtk_wifi_mcu_pm_bss_abort(wf, mvif->bss_idx);
		mtk_wifi_mcu_set_bss_info(wf, mvif, info, false);
		mvif->connected = false;
	}
}

static void mtk_wifi_ops_vif_cfg_changed(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 u64 changed)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running || !mvif->active)
		return;

	if (changed & BSS_CHANGED_ASSOC)
		mtk_wifi_sync_sta_assoc(wf, mvif, &vif->bss_conf);

	if ((changed & BSS_CHANGED_PS) && mvif->connected)
		mtk_wifi_mcu_set_ps_profile(wf, mvif->bss_idx,
					    vif->cfg.ps ? 2 : 0);
}

static void mtk_wifi_ops_link_info_changed(struct ieee80211_hw *hw,
					   struct ieee80211_vif *vif,
					   struct ieee80211_bss_conf *info,
					  u64 changed)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running || !mvif->active)
		return;

	if (changed & BSS_CHANGED_BSSID)
		ether_addr_copy(mvif->bssid, info->bssid);

	if (vif->type == NL80211_IFTYPE_AP &&
	    (changed & (BSS_CHANGED_BEACON_ENABLED | BSS_CHANGED_BEACON))) {
		if (info->enable_beacon) {
			struct sk_buff *bcn = ieee80211_beacon_get(hw, vif, 0);

			if (!mvif->connected) {
				struct cfg80211_chan_def chandef =
					info->chanreq.oper.chan ?
					info->chanreq.oper :
					wf->hw->conf.chandef;
				u8 tok = 0;

				mtk_wifi_mcu_ch_privilege(wf, mvif->bss_idx,
							  &chandef,
							  MTK_CH_PRIV_REQ_GO_START_BSS,
							  5000, &tok);
				mtk_wifi_mcu_update_wmm(wf, mvif);
				mtk_wifi_mcu_set_bss_info(wf, mvif, info, true);
				if (bcn)
					mtk_wifi_mcu_update_beacon(wf, mvif, bcn);
				mtk_wifi_mcu_pm_bss_created(wf, mvif, info);
				if (tok)
					mtk_wifi_mcu_ch_privilege_abort(wf,
									mvif->bss_idx,
									tok);
				mvif->connected = true;
			} else if (bcn) {
				mtk_wifi_mcu_update_beacon(wf, mvif, bcn);
			}
			dev_kfree_skb(bcn);
		} else if (mvif->connected) {
			mtk_wifi_mcu_pm_bss_abort(wf, mvif->bss_idx);
			mtk_wifi_mcu_set_bss_info(wf, mvif, info, false);
			mvif->connected = false;
		}
	}

	if ((changed & (BSS_CHANGED_ERP_CTS_PROT | BSS_CHANGED_ERP_PREAMBLE |
			BSS_CHANGED_ERP_SLOT | BSS_CHANGED_HT)) &&
	    mvif->connected)
		mtk_wifi_mcu_set_bss_info(wf, mvif, info, true);
}

static int mtk_wifi_ops_sta_state(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta,
				  enum ieee80211_sta_state old_state,
				  enum ieee80211_sta_state new_state)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	struct mtk_wifi_sta *msta = (struct mtk_wifi_sta *)sta->drv_priv;
	int ret = 0;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return (new_state < old_state) ? 0 : -ENODEV;

	if (old_state == IEEE80211_STA_NOTEXIST &&
	    new_state == IEEE80211_STA_NONE) {
		int idx = mtk_wifi_alloc_wtbl(wf);

		if (idx < 0)
			return idx;
		msta->sta = sta;
		msta->sta_idx = idx;
		msta->wlan_idx = idx;
		msta->bss_idx = mvif->bss_idx;
		msta->valid = true;
		wf->wtbl_stas[idx] = msta;
		if (vif->type == NL80211_IFTYPE_STATION)
			mvif->ap_sta_idx = idx;

		ret = mtk_wifi_mcu_update_sta(wf, mvif, msta, sta,
					      MTK_STA_STATE_1);
		if (ret) {
			msta->valid = false;
			mtk_wifi_free_wtbl(wf, idx);
		}
	} else if (old_state == IEEE80211_STA_NONE &&
		   new_state == IEEE80211_STA_AUTH) {
		ret = mtk_wifi_mcu_update_sta(wf, mvif, msta, sta,
					      MTK_STA_STATE_2);
	} else if (old_state == IEEE80211_STA_AUTH &&
		   new_state == IEEE80211_STA_ASSOC) {
		/*
		 * For infrastructure STA, defer STA_STATE_3 until
		 * mtk_wifi_sync_sta_assoc() sends CID_SET_BSS_INFO(CONNECTED)
		 * first (matching OOT aisUpdateBssInfoForJOIN -> STA_STATE_3),
		 * so firmware initializes WTBL rate control on the active
		 * band/bandwidth instead of a stale or disconnected BSS.
		 */
		if (vif->type != NL80211_IFTYPE_STATION || mvif->connected)
			ret = mtk_wifi_mcu_update_sta(wf, mvif, msta, sta,
						      MTK_STA_STATE_3);
	} else if (old_state == IEEE80211_STA_NONE &&
		   new_state == IEEE80211_STA_NOTEXIST) {
		if (msta->valid) {
			mtk_wifi_mcu_remove_sta(wf, MTK_STA_REC_ACT_STA,
						msta->sta_idx, mvif->bss_idx);
			if (vif->type == NL80211_IFTYPE_STATION &&
			    mvif->ap_sta_idx == msta->sta_idx)
				mvif->ap_sta_idx = 0xFF;
			msta->valid = false;
			mtk_wifi_free_wtbl(wf, msta->wlan_idx);
		}
	}

	return ret;
}

static int mtk_wifi_ops_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
				struct ieee80211_vif *vif,
				struct ieee80211_sta *sta,
				struct ieee80211_key_conf *key)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	struct mtk_wifi_sta *msta = sta ?
		(struct mtk_wifi_sta *)sta->drv_priv : NULL;
	int ret;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return (cmd == DISABLE_KEY) ? 0 : -ENODEV;

	ret = mtk_wifi_mcu_set_key(wf, cmd, mvif, msta, key);
	if (!ret && cmd == SET_KEY) {
		key->hw_key_idx = key->keyidx;
		/*
		 * CONNAC1x hardware generates IV/PN and MIC autonomously; do
		 * NOT set IEEE80211_KEY_FLAG_GENERATE_IV (which instructs
		 * mac80211 to prepend a software IV header before encryption).
		 */
		if (key->cipher == WLAN_CIPHER_SUITE_AES_CMAC)
			key->flags |= IEEE80211_KEY_FLAG_GENERATE_MMIE;
	}
	return ret;
}

static int mtk_wifi_ops_conf_tx(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif,
				unsigned int link_id, u16 ac,
				const struct ieee80211_tx_queue_params *params)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	int mtk_idx;

	switch (ac) {
	case IEEE80211_AC_BE:
		mtk_idx = 0;
		break;
	case IEEE80211_AC_BK:
		mtk_idx = 1;
		break;
	case IEEE80211_AC_VI:
		mtk_idx = 2;
		break;
	case IEEE80211_AC_VO:
		mtk_idx = 3;
		break;
	default:
		return -EINVAL;
	}

	guard(mutex)(&wf->state_lock);
	mvif->wmm[mtk_idx].cw_min = cpu_to_le16(params->cw_min);
	mvif->wmm[mtk_idx].cw_max = cpu_to_le16(params->cw_max);
	mvif->wmm[mtk_idx].txop_limit = cpu_to_le16(params->txop);
	mvif->wmm[mtk_idx].aifsn = cpu_to_le16(params->aifs);
	mvif->wmm[mtk_idx].is_acm = params->acm ? 1 : 0;

	if (wf->fw_running && mvif->connected)
		return mtk_wifi_mcu_update_wmm(wf, mvif);

	return 0;
}

static int mtk_wifi_ops_hw_scan(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif,
				struct ieee80211_scan_request *hw_req)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running || !mvif->active)
		return -ENODEV;
	if (wf->scanning)
		return -EBUSY;

	return mtk_wifi_mcu_scan_start(wf, mvif, &hw_req->req);
}

static void mtk_wifi_ops_cancel_hw_scan(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif)
{
	struct mtk_wifi_dev *wf = hw->priv;

	guard(mutex)(&wf->state_lock);
	if (wf->scanning) {
		struct cfg80211_scan_info info = { .aborted = true };

		if (wf->fw_running)
			mtk_wifi_mcu_scan_cancel(wf);
		wf->scanning = false;
		ieee80211_scan_completed(hw, &info);
	}
}

static void mtk_wifi_roc_expire_work(struct work_struct *work)
{
	struct mtk_wifi_dev *wf =
		container_of(work, struct mtk_wifi_dev, roc_work.work);

	guard(mutex)(&wf->state_lock);
	if (!wf->roc_active)
		return;

	if (wf->fw_running)
		mtk_wifi_mcu_ch_privilege_abort(wf, wf->roc_bss_idx,
						wf->roc_token);
	wf->roc_active = false;
	ieee80211_remain_on_channel_expired(wf->hw);
}

static int mtk_wifi_ops_remain_on_channel(struct ieee80211_hw *hw,
					  struct ieee80211_vif *vif,
					  struct ieee80211_channel *chan,
					  int duration,
					  enum ieee80211_roc_type type)
{
	struct mtk_wifi_dev *wf = hw->priv;
	struct mtk_wifi_vif *mvif = (struct mtk_wifi_vif *)vif->drv_priv;
	struct cfg80211_chan_def chandef;
	int ret;

	cfg80211_chandef_create(&chandef, chan, NL80211_CHAN_NO_HT);

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running || !mvif->active)
		return -ENODEV;
	if (wf->roc_active)
		return -EBUSY;

	ret = mtk_wifi_mcu_ch_privilege(wf, mvif->bss_idx, &chandef,
					MTK_CH_PRIV_REQ_ROC, duration,
					&wf->roc_token);
	if (ret)
		return ret;

	wf->roc_bss_idx = mvif->bss_idx;
	wf->roc_active = true;
	ieee80211_ready_on_channel(hw);
	queue_delayed_work(wf->wq, &wf->roc_work, msecs_to_jiffies(duration));
	return 0;
}

static int mtk_wifi_ops_cancel_remain_on_channel(struct ieee80211_hw *hw,
						 struct ieee80211_vif *vif)
{
	struct mtk_wifi_dev *wf = hw->priv;

	cancel_delayed_work_sync(&wf->roc_work);

	guard(mutex)(&wf->state_lock);
	if (wf->roc_active) {
		if (wf->fw_running)
			mtk_wifi_mcu_ch_privilege_abort(wf, wf->roc_bss_idx,
							wf->roc_token);
		wf->roc_active = false;
	}
	return 0;
}

static int mtk_wifi_ops_ampdu_action(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_ampdu_params *params)
{
	/* Firmware manages BA sessions autonomously on SOC2_2 */
	return 0;
}

static int mtk_wifi_ops_set_rts_threshold(struct ieee80211_hw *hw,
					  int radio_idx, u32 value)
{
	return 0;
}

#ifdef CONFIG_PM
static int mtk_wifi_ops_suspend(struct ieee80211_hw *hw,
				struct cfg80211_wowlan *wowlan)
{
	struct mtk_wifi_dev *wf = hw->priv;
	int i;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return 0;

	for (i = 0; i < MTK_WIFI_MAX_BSS; i++) {
		if (wf->vifs[i] && wf->vifs[i]->active)
			mtk_wifi_mcu_set_suspend(wf, i, true);
	}

	if (wf->host_status_emi_off)
		mtk_connsys_emi_write_u32(wf->connsys,
					  wf->host_status_emi_off & 0x00FFFFFFU,
					  MTK_WIFI_HOST_STATUS_SUSPEND);

	/*
	 * CRITICAL for s2idle deep standby: arm Wi-Fi IRQ wake ONLY when
	 * WoWLAN is explicitly configured!
	 */
	if (wowlan) {
		mtk_wifi_mcu_set_wowlan(wf, wowlan, true);
		wf->wowlan_active = true;
		enable_irq_wake(wf->irq);
		wf->irq_wake_enabled = true;
	} else {
		wf->wowlan_active = false;
	}

	wf->suspended = true;
	mtk_wifi_lp_own_put(wf);
	return 0;
}

static int mtk_wifi_ops_resume(struct ieee80211_hw *hw)
{
	struct mtk_wifi_dev *wf = hw->priv;
	int i;

	guard(mutex)(&wf->state_lock);
	if (!wf->fw_running)
		return 0;

	if (wf->irq_wake_enabled) {
		disable_irq_wake(wf->irq);
		wf->irq_wake_enabled = false;
	}

	wf->suspended = false;
	mtk_wifi_lp_own_get(wf);

	if (wf->wowlan_active) {
		mtk_wifi_mcu_set_wowlan(wf, NULL, false);
		wf->wowlan_active = false;
	}

	if (wf->host_status_emi_off)
		mtk_connsys_emi_write_u32(wf->connsys,
					  wf->host_status_emi_off & 0x00FFFFFFU,
					  MTK_WIFI_HOST_STATUS_RESUME);

	for (i = 0; i < MTK_WIFI_MAX_BSS; i++) {
		if (wf->vifs[i] && wf->vifs[i]->active)
			mtk_wifi_mcu_set_suspend(wf, i, false);
	}

	return 0;
}
#endif

static const struct ieee80211_ops mtk_wifi_ops = {
	.tx = mtk_wifi_ops_tx,
	.wake_tx_queue = ieee80211_handle_wake_tx_queue,
	.start = mtk_wifi_ops_start,
	.stop = mtk_wifi_ops_stop,
	.add_interface = mtk_wifi_ops_add_interface,
	.remove_interface = mtk_wifi_ops_remove_interface,
	.change_interface = mtk_wifi_ops_change_interface,
	.config = mtk_wifi_ops_config,
	.configure_filter = mtk_wifi_ops_configure_filter,
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
	.vif_cfg_changed = mtk_wifi_ops_vif_cfg_changed,
	.link_info_changed = mtk_wifi_ops_link_info_changed,
	.sta_state = mtk_wifi_ops_sta_state,
	.set_key = mtk_wifi_ops_set_key,
	.conf_tx = mtk_wifi_ops_conf_tx,
	.hw_scan = mtk_wifi_ops_hw_scan,
	.cancel_hw_scan = mtk_wifi_ops_cancel_hw_scan,
	.remain_on_channel = mtk_wifi_ops_remain_on_channel,
	.cancel_remain_on_channel = mtk_wifi_ops_cancel_remain_on_channel,
	.mgd_prepare_tx = mtk_wifi_ops_mgd_prepare_tx,
	.mgd_complete_tx = mtk_wifi_ops_mgd_complete_tx,
	.ampdu_action = mtk_wifi_ops_ampdu_action,
	.set_rts_threshold = mtk_wifi_ops_set_rts_threshold,
#ifdef CONFIG_PM
	.suspend = mtk_wifi_ops_suspend,
	.resume = mtk_wifi_ops_resume,
#endif
};

/* =========================================================================
 * Band Registration, Hardware Bring-Up & CONNSYS Reset Recovery
 * ========================================================================= */
static void mtk_wifi_setup_bands(struct mtk_wifi_dev *wf)
{
	struct wiphy *wiphy = wf->hw->wiphy;
	struct ieee80211_supported_band *s2 = &wf->sband_2g;
	struct ieee80211_supported_band *s5 = &wf->sband_5g;

	s2->band = NL80211_BAND_2GHZ;
	s2->channels = devm_kmemdup(wf->dev, mtk_wifi_ch_2g,
				    sizeof(mtk_wifi_ch_2g), GFP_KERNEL);
	s2->n_channels = ARRAY_SIZE(mtk_wifi_ch_2g);
	s2->bitrates = mtk_wifi_rates;
	s2->n_bitrates = ARRAY_SIZE(mtk_wifi_rates);
	s2->ht_cap.ht_supported = true;
	s2->ht_cap.cap = IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
			 IEEE80211_HT_CAP_SGI_20 | IEEE80211_HT_CAP_SGI_40 |
			 (1 << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	s2->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	s2->ht_cap.ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
	s2->ht_cap.mcs.rx_mask[0] = 0xFF; /* 1x1 MCS 0..7 */
	s2->ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	if (s2->channels)
		wiphy->bands[NL80211_BAND_2GHZ] = s2;

	if (wf->cap_5g) {
		s5->band = NL80211_BAND_5GHZ;
		s5->channels = devm_kmemdup(wf->dev, mtk_wifi_ch_5g,
					    sizeof(mtk_wifi_ch_5g), GFP_KERNEL);
		s5->n_channels = ARRAY_SIZE(mtk_wifi_ch_5g);
		s5->bitrates = &mtk_wifi_rates[4]; /* OFDM 6..54M */
		s5->n_bitrates = ARRAY_SIZE(mtk_wifi_rates) - 4;
		s5->ht_cap = s2->ht_cap;
		if (wf->cap_vht && mtk_wifi_vht_enable) {
			__le16 mcs_map = cpu_to_le16(0xFFFC |
						     IEEE80211_VHT_MCS_SUPPORT_0_9);

			s5->vht_cap.vht_supported = true;
			s5->vht_cap.cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_3895 |
					  IEEE80211_VHT_CAP_SHORT_GI_80 |
					  IEEE80211_VHT_CAP_RXLDPC |
					  IEEE80211_VHT_CAP_RXSTBC_1 |
					  (7 << IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT);
			s5->vht_cap.vht_mcs.rx_mcs_map = mcs_map;
			s5->vht_cap.vht_mcs.tx_mcs_map = mcs_map;
		}
		if (s5->channels)
			wiphy->bands[NL80211_BAND_5GHZ] = s5;
	}
}

static int mtk_wifi_hw_bringup(struct mtk_wifi_dev *wf)
{
	int ret;

	ret = mtk_connsys_func_on(wf->connsys, MTK_CONNSYS_FUNC_WIFI);
	if (ret)
		return ret;

	wf->fw_own = true;
	wf->lp_refcnt = 0;

	ret = mtk_wifi_lp_own_get(wf);
	if (ret)
		goto err_func;

	ret = mtk_wifi_pdma_init(wf, false);
	if (ret)
		goto err_lp;

	ret = mtk_wifi_download_fw(wf);
	if (ret)
		goto err_pdma;

	wf->fw_running = true;
	mtk_wifi_irq_enable(wf, true);

	ret = mtk_wifi_mcu_boot_init(wf);
	if (ret)
		goto err_irq;

	return 0;

err_irq:
	wf->fw_running = false;
	mtk_wifi_irq_enable(wf, false);
err_pdma:
	mtk_wifi_pdma_enable(wf, false);
err_lp:
	mtk_wifi_lp_own_put(wf);
err_func:
	mtk_connsys_func_off(wf->connsys, MTK_CONNSYS_FUNC_WIFI);
	return ret;
}

static void mtk_wifi_init_work(struct work_struct *work)
{
	struct mtk_wifi_dev *wf =
		container_of(work, struct mtk_wifi_dev, init_work);
	struct ieee80211_hw *hw = wf->hw;
	int ret;

	ret = mtk_connsys_wait_ready(wf->connsys, 60000);
	if (ret) {
		dev_err(wf->dev, "CONNSYS core not ready (%d); Wi-Fi aborted\n",
			ret);
		return;
	}

	ret = mtk_wifi_dma_alloc_pool(wf);
	if (ret)
		return;

	ret = mtk_wifi_hw_bringup(wf);
	if (ret) {
		dev_err(wf->dev, "Wi-Fi hardware bring-up failed: %d\n", ret);
		mtk_wifi_dma_free_pool(wf);
		return;
	}

	SET_IEEE80211_PERM_ADDR(hw, wf->mac_addr);
	mtk_wifi_setup_bands(wf);

	ret = ieee80211_register_hw(hw);
	if (ret) {
		dev_err(wf->dev, "ieee80211_register_hw failed: %d\n", ret);
		wf->fw_running = false;
		mtk_wifi_irq_enable(wf, false);
		mtk_wifi_pdma_enable(wf, false);
		mtk_connsys_func_off(wf->connsys, MTK_CONNSYS_FUNC_WIFI);
		mtk_wifi_dma_free_pool(wf);
		return;
	}

	wf->hw_registered = true;
	dev_info(wf->dev, "MT6789 SOC2_2 mac80211 Wi-Fi registered (MAC %pM)\n",
		 wf->mac_addr);
}

static void mtk_wifi_reset_work(struct work_struct *work)
{
	struct mtk_wifi_dev *wf =
		container_of(work, struct mtk_wifi_dev, reset_work);
	int ret;

	guard(mutex)(&wf->state_lock);
	if (!wf->hw_registered)
		return;

	ret = mtk_wifi_hw_bringup(wf);
	if (ret) {
		dev_err(wf->dev, "Wi-Fi post-reset bring-up failed: %d\n", ret);
		return;
	}

	ieee80211_restart_hw(wf->hw);
}

static int mtk_wifi_reset_notifier(struct notifier_block *nb,
				   unsigned long event, void *data)
{
	struct mtk_wifi_dev *wf =
		container_of(nb, struct mtk_wifi_dev, reset_nb);

	if (event == MTK_CONNSYS_RESET_START) {
		if (wf->hw_registered)
			ieee80211_stop_queues(wf->hw);
		wf->fw_running = false;
		mtk_wifi_irq_enable(wf, false);
		mtk_wifi_tokens_flush(wf);
		mtk_wifi_pid_flush(wf);
	} else if (event == MTK_CONNSYS_RESET_END) {
		queue_work(wf->wq, &wf->reset_work);
	}

	return NOTIFY_OK;
}

/* =========================================================================
 * Platform Driver Probe / Remove
 * ========================================================================= */
static int mtk_wifi_probe(struct platform_device *pdev)
{
	struct mtk_connsys_dev *connsys;
	struct ieee80211_hw *hw;
	struct mtk_wifi_dev *wf;
	int ret;

	connsys = mtk_connsys_get(&pdev->dev);
	if (!connsys)
		return -EPROBE_DEFER;

	hw = ieee80211_alloc_hw(sizeof(*wf), &mtk_wifi_ops);
	if (!hw) {
		mtk_connsys_put(connsys);
		return -ENOMEM;
	}

	SET_IEEE80211_DEV(hw, &pdev->dev);
	wf = hw->priv;
	wf->dev = &pdev->dev;
	wf->pdev = pdev;
	wf->hw = hw;
	wf->connsys = connsys;

	mutex_init(&wf->lp_lock);
	mutex_init(&wf->mcu_lock);
	mutex_init(&wf->state_lock);
	spin_lock_init(&wf->pid_lock);
	init_completion(&wf->mcu_comp);
	init_completion(&wf->ch_priv_comp);
	init_completion(&wf->sta_act_comp);
	init_completion(&wf->pkey_comp);

	wf->csr_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wf->csr_base)) {
		ret = PTR_ERR(wf->csr_base);
		goto err_hw;
	}

	wf->irq = platform_get_irq(pdev, 0);
	if (wf->irq < 0) {
		ret = wf->irq;
		goto err_hw;
	}

	ret = devm_request_threaded_irq(&pdev->dev, wf->irq, NULL,
					mtk_wifi_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"mtk-connsys-wifi", wf);
	if (ret)
		goto err_hw;

	wf->wq = alloc_ordered_workqueue("mtk-connsys-wifi", WQ_MEM_RECLAIM);
	if (!wf->wq) {
		ret = -ENOMEM;
		goto err_hw;
	}

	INIT_WORK(&wf->init_work, mtk_wifi_init_work);
	INIT_WORK(&wf->reset_work, mtk_wifi_reset_work);
	INIT_DELAYED_WORK(&wf->roc_work, mtk_wifi_roc_expire_work);

	/* Configure mac80211 hardware capabilities */
	hw->queues = IEEE80211_NUM_ACS;
	hw->max_rates = 4;
	hw->max_rate_tries = 7;
	hw->vif_data_size = sizeof(struct mtk_wifi_vif);
	hw->sta_data_size = sizeof(struct mtk_wifi_sta);
	hw->extra_tx_headroom = 0;

	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, HAS_RATE_CONTROL);
	ieee80211_hw_set(hw, SUPPORTS_PS);
	ieee80211_hw_set(hw, SUPPORTS_DYNAMIC_PS);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	ieee80211_hw_set(hw, CONNECTION_MONITOR);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, SINGLE_SCAN_ON_ALL_BANDS);
	ieee80211_hw_set(hw, NEEDS_UNIQUE_STA_ADDR);

	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_AP) |
				     BIT(NL80211_IFTYPE_P2P_CLIENT) |
				     BIT(NL80211_IFTYPE_P2P_GO) |
				     BIT(NL80211_IFTYPE_MONITOR);
	hw->wiphy->cipher_suites = mtk_wifi_ciphers;
	hw->wiphy->n_cipher_suites = ARRAY_SIZE(mtk_wifi_ciphers);
	hw->wiphy->max_scan_ssids = 10;
	hw->wiphy->max_scan_ie_len = 600;
	hw->wiphy->max_remain_on_channel_duration = 5000;
	hw->wiphy->features |= NL80211_FEATURE_SAE |
			       NL80211_FEATURE_SCAN_RANDOM_MAC_ADDR;
#ifdef CONFIG_PM
	hw->wiphy->wowlan = &mtk_wifi_wowlan_support;
#endif

	wf->reset_nb.notifier_call = mtk_wifi_reset_notifier;
	mtk_connsys_register_reset_notifier(connsys, &wf->reset_nb);

	platform_set_drvdata(pdev, wf);
	queue_work(wf->wq, &wf->init_work);
	return 0;

err_hw:
	ieee80211_free_hw(hw);
	mtk_connsys_put(connsys);
	return ret;
}

static void mtk_wifi_remove(struct platform_device *pdev)
{
	struct mtk_wifi_dev *wf = platform_get_drvdata(pdev);

	mtk_connsys_unregister_reset_notifier(wf->connsys, &wf->reset_nb);
	cancel_work_sync(&wf->init_work);
	cancel_work_sync(&wf->reset_work);
	cancel_delayed_work_sync(&wf->roc_work);

	if (wf->hw_registered) {
		wf->hw_registered = false;
		ieee80211_unregister_hw(wf->hw);
	}

	if (wf->fw_running) {
		mtk_wifi_mcu_power_off(wf);
		wf->fw_running = false;
		mtk_wifi_irq_enable(wf, false);
		mtk_wifi_pdma_enable(wf, false);
		mtk_connsys_func_off(wf->connsys, MTK_CONNSYS_FUNC_WIFI);
	}

	mtk_wifi_tokens_flush(wf);
	mtk_wifi_pid_flush(wf);
	mtk_wifi_dma_free_pool(wf);
	destroy_workqueue(wf->wq);
	ieee80211_free_hw(wf->hw);
	mtk_connsys_put(wf->connsys);
}

static const struct of_device_id mtk_wifi_of_match[] = {
	{ .compatible = "mediatek,mt6789-wifi" },
	{ .compatible = "mediatek,wifi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_wifi_of_match);

static struct platform_driver mtk_wifi_driver = {
	.probe = mtk_wifi_probe,
	.remove = mtk_wifi_remove,
	.driver = {
		.name = "mtk-connsys-wifi",
		.of_match_table = mtk_wifi_of_match,
	},
};
module_platform_driver(mtk_wifi_driver);

MODULE_AUTHOR("cpday11-dev <dev@cpday11-dev.github.io>");
MODULE_DESCRIPTION("MediaTek MT6789 CONNSYS SOC2_2 mac80211 Wi-Fi Driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("WIFI_RAM_CODE_soc2_2_1d_1.bin");
MODULE_FIRMWARE("WIFI_RAM_CODE_soc2_2_1e_1.bin");
