/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 (SOC2_2) Wi-Fi Firmware Download & MCU Wire Protocol
 *
 * Every command/event struct below matches the exact pahole-verified ABI of
 * WIFI_RAM_CODE_soc2_2_1{d,e}_1.bin (with explicit padding holes verified via
 * compile-time static_assert).
 */

#ifndef __MTK_WIFI_MCU_H__
#define __MTK_WIFI_MCU_H__

#include <linux/build_bug.h>
#include <linux/types.h>

/* =========================================================================
 * Firmware Binary Trailer & INIT FWDL Framing (TX Ring 3 / RX Ring 1)
 * ========================================================================= */
#define MTK_FW_MAX_SECTIONS		10
#define MTK_FW_SCATTER_CHUNK		2048

#define FW_FEAT_ENCRY			BIT(0)
#define FW_FEAT_KEY_MASK		GENMASK(2, 1)
#define FW_FEAT_COMPRESS		BIT(3)
#define FW_FEAT_ENCRY_SCRAMBLE		BIT(4)
#define FW_FEAT_OVERRIDE_RAM_ADDR	BIT(5)
#define FW_FEAT_NOT_DOWNLOAD		BIT(6)
#define FW_FEAT_DL_TO_EMI		BIT(7)

#define DL_MODE_ENCRY			BIT(0)
#define DL_MODE_RESET_SEC_IV		BIT(3)
#define DL_MODE_ENCRY_SCRAMBLE		BIT(6)
#define DL_MODE_NEED_ACK		BIT(31)

#define FW_START_OVERRIDE_ADDR		BIT(0)

struct mtk_fw_tailer_common {
	u8 chip_info;
	u8 eco_code;
	u8 region_num;
	u8 format_ver;
	u8 format_flag;
	u8 rsv[2];
	char ram_version[10];
	char ram_built_date[15];
	__le32 crc;
} __packed;

struct mtk_fw_tailer_region {
	__le32 crc;
	__le32 real_size;
	__le32 block_size;
	u8 rsv1[4];
	__le32 addr;
	__le32 len;
	u8 feature_set;
	u8 rsv2[15];
} __packed;

static_assert(sizeof(struct mtk_fw_tailer_common) == 36);
static_assert(sizeof(struct mtk_fw_tailer_region) == 40);

/* 64-byte INIT TX header for FWDL commands & scatter data */
#define INIT_CMD_PQ_ID			0x8000U
#define INIT_CMD_PDA_PQ_ID		0xF800U
#define INIT_CMD_PKT_TYPE_ID		0xA0U
#define INIT_PKT_FT_CMD			0x02U
#define INIT_PKT_FT_PDA_FWDL		0x03U

#define INIT_CMD_ID_DOWNLOAD_CONFIG	1
#define INIT_CMD_ID_WIFI_START		2
#define INIT_EVT_ID_CMD_RESULT		1

struct mtk_init_tx_hdr {
	__le16 hw_tx_byte_count;
	__le16 hw_pq_id;
	u8 hw_wlan_idx;
	u8 hw_hdr_fmt;
	u8 hw_hdr_pad;
	u8 hw_pkt_ft;
	__le32 hw_rsv[6];
	__le16 cmd_tx_byte_count;
	__le16 cmd_pq_id;
	u8 cid;
	u8 pkt_type_id;
	u8 rsv0;
	u8 seq_num;
	__le32 rsv1[6];
} __packed;

struct mtk_init_cmd_dl_cfg {
	__le32 addr;
	__le32 len;
	__le32 data_mode;
} __packed;

struct mtk_init_cmd_wifi_start {
	__le32 override_flag;
	__le32 addr;
} __packed;

struct mtk_init_evt_hdr {
	__le16 rx_byte_count;
	__le16 pkt_type;	/* 0xE000 */
	u8 eid;
	u8 seq_num;
	u8 rsv[2];
} __packed;

struct mtk_init_evt_cmd_result {
	u8 status;
	u8 cid;
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_init_tx_hdr) == 64);
static_assert(sizeof(struct mtk_init_cmd_dl_cfg) == 12);
static_assert(sizeof(struct mtk_init_cmd_wifi_start) == 8);
static_assert(sizeof(struct mtk_init_evt_hdr) == 8);
static_assert(sizeof(struct mtk_init_evt_cmd_result) == 4);

/* =========================================================================
 * Runtime MCU Command (64B) & Event (12B) Headers
 * ========================================================================= */
#define WIFI_CMD_PQ_ID			0x8000U
#define WIFI_CMD_PKT_TYPE_ID		0xA0U
#define WIFI_CMD_S2D_H2N_H2C		0x03U

struct mtk_wifi_cmd_hdr {
	__le16 hw_tx_byte_count;
	__le16 hw_pq_id;
	u8 hw_wlan_idx;
	u8 hw_hdr_fmt;
	u8 hw_hdr_pad;
	u8 hw_pkt_ft;
	__le32 hw_rsv[6];
	__le16 length;
	__le16 pq_id;
	u8 cid;
	u8 pkt_type_id;
	u8 set_query;		/* 1=Set, 0=Query */
	u8 seq_num;
	u8 d2b0_rev;
	u8 ext_cid;
	u8 s2d_index;
	u8 ext_cmd_opt;
	u8 cmd_ver;
	u8 rsv2[3];
	__le32 rsv3[4];
} __packed;

struct mtk_wifi_evt_hdr {
	__le16 pkt_len;
	__le16 pkt_type;	/* 0xE000 */
	u8 eid;
	u8 seq_num;
	u8 evt_ver;
	u8 rsv0;
	u8 ext_eid;
	u8 rsv1[2];
	u8 s2d_index;
} __packed;

static_assert(sizeof(struct mtk_wifi_cmd_hdr) == 64);
static_assert(sizeof(struct mtk_wifi_evt_hdr) == 12);

/* MCU Command IDs (SOC2_2 / gen4m CE firmware) */
enum mtk_wifi_cid {
	CID_BASIC_CONFIG		= 0x02,
	CID_SCAN_REQ_V2			= 0x03,
	CID_NIC_POWER_CTRL		= 0x04,
	CID_POWER_SAVE_MODE		= 0x05,
	CID_ADD_REMOVE_KEY		= 0x07,
	CID_DEFAULT_KEY_ID		= 0x08,
	CID_SET_RX_FILTER		= 0x0A,
	CID_SET_DOMAIN_INFO		= 0x0F,
	CID_BSS_ACTIVATE_CTRL		= 0x11,
	CID_SET_BSS_INFO		= 0x12,
	CID_UPDATE_STA_RECORD		= 0x13,
	CID_REMOVE_STA_RECORD		= 0x14,
	CID_PM_BSS_CREATED		= 0x15,
	CID_PM_BSS_CONNECTED		= 0x16,
	CID_PM_BSS_ABORT		= 0x17,
	CID_UPDATE_BEACON_CONTENT	= 0x18,
	CID_SET_BSS_RLM_PARAM		= 0x19,
	CID_SCAN_CANCEL			= 0x1B,
	CID_CH_PRIVILEGE		= 0x1C,
	CID_UPDATE_WMM_PARMS		= 0x1D,
	CID_TX_AMPDU			= 0x1F,
	CID_SET_DBDC_PARMS		= 0x28,
	CID_SET_NVRAM_SETTINGS		= 0x48,
	CID_SET_COUNTRY_POWER_LIMIT	= 0x49,
	CID_SET_WOWLAN			= 0x4A,
	CID_SET_SUSPEND_MODE		= 0x58,
	CID_SET_PF_CAPABILITY		= 0x59,
	CID_GET_NIC_CAPABILITY_V2	= 0x8A,
	CID_EXT_MAGIC			= 0xED,
	CID_SET_MONITOR			= 0xFC,
};

/* MCU Event IDs */
enum mtk_wifi_eid {
	EID_MIC_ERR_INFO		= 0x04,
	EID_RX_ADDBA			= 0x0A,
	EID_RX_DELBA			= 0x0B,
	EID_ACTIVATE_STA_REC		= 0x0C,
	EID_SCAN_DONE			= 0x0D,
	EID_TX_DONE			= 0x0F,
	EID_CH_PRIVILEGE		= 0x10,
	EID_BSS_ABSENCE_PRESENCE	= 0x11,
	EID_STA_CHANGE_PS_MODE		= 0x12,
	EID_BSS_BEACON_TIMEOUT		= 0x13,
	EID_STA_AGING_TIMEOUT		= 0x19,
	EID_ADD_PKEY_DONE		= 0x24,
	EID_TX_ADDBA			= 0x2E,
	EID_NIC_CAPABILITY_V2		= 0xEC,
	EID_EXT_MAGIC			= 0xED,
	EID_CMD_RESULT			= 0xFD,
};

/* NIC Capability V2 TLV tags */
enum mtk_cap_v2_tag {
	TAG_CAP_TX_RESOURCE		= 0x00,
	TAG_CAP_HW_VERSION		= 0x05,
	TAG_CAP_SW_VERSION		= 0x06,
	TAG_CAP_MAC_ADDR		= 0x07,
	TAG_CAP_PHY_CAP			= 0x08,
	TAG_CAP_MAC_CAP			= 0x09,
	TAG_CAP_HOST_STATUS_EMI_OFF	= 0x19,
};

struct mtk_evt_cap_v2_hdr {
	__le16 total_elements;
	u8 rsv[2];
} __packed;

struct mtk_cap_v2_elem_hdr {
	__le32 tag_type;
	__le32 body_len;
} __packed;

struct mtk_cap_mac_cap {
	u8 hw_bssid_num;
	u8 wmm_set;
	u8 wtbl_entry_num;
	u8 rsv;
} __packed;

struct mtk_cap_phy_cap {
	u8 ht;
	u8 vht;
	u8 band_5g;
	u8 max_bw;
	u8 nss;
	u8 dbdc;
	u8 tx_ldpc;
	u8 rx_ldpc;
	u8 tx_stbc;
	u8 rx_stbc;
	u8 wifi_path;
	u8 he;
} __packed;

/* CID_BASIC_CONFIG (0x02) — 12 bytes */
struct mtk_cmd_basic_config {
	u8 native_80211;
	u8 assert_path;
	u8 debug_level;
	u8 rsv0;
	__le16 rx_checksum;
	__le16 tx_checksum;
	u8 ctrl_segment;
	u8 rsv1[3];
} __packed;

static_assert(sizeof(struct mtk_cmd_basic_config) == 12);

/* CID_NIC_POWER_CTRL (0x04) — 4 bytes */
struct mtk_cmd_nic_power_ctrl {
	u8 power_mode;		/* 0=normal, 1=power off */
	u8 rsv[3];
} __packed;

static_assert(sizeof(struct mtk_cmd_nic_power_ctrl) == 4);

/* CID_POWER_SAVE_MODE (0x05) — 4 bytes */
struct mtk_cmd_ps_profile {
	u8 bss_idx;
	u8 ps_profile;		/* 0=CAM, 1=MAX_PSP, 2=FAST_SWITCH */
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_cmd_ps_profile) == 4);

/* CID_SET_RX_FILTER (0x0A) — 68 bytes */
#define MTK_RX_FILTER_DIRECTED		BIT(0)
#define MTK_RX_FILTER_MULTICAST		BIT(1)
#define MTK_RX_FILTER_ALL_MULTICAST	BIT(2)
#define MTK_RX_FILTER_BROADCAST		BIT(3)
#define MTK_RX_FILTER_PROMISCUOUS	BIT(5)
#define MTK_RX_FILTER_ASSOC_REQ		BIT(28)
#define MTK_RX_FILTER_AUTH		BIT(29)
#define MTK_RX_FILTER_ACTION		BIT(30)
#define MTK_RX_FILTER_PROBE_REQ		BIT(31)

struct mtk_cmd_rx_filter {
	__le32 filter;
	u8 rsv[64];
} __packed;

static_assert(sizeof(struct mtk_cmd_rx_filter) == 68);

/* CID_SET_DOMAIN_INFO (0x0F, V1) — 56 bytes */
struct mtk_cmd_subband_info {
	u8 reg_class;
	u8 band;		/* 1=2G4, 2=5G */
	u8 ch_span;
	u8 first_ch;
	u8 num_ch;
	u8 rsv[3];
} __packed;

struct mtk_cmd_set_domain_info {
	__le16 country_code;
	__le16 is_passive_scan;
	struct mtk_cmd_subband_info subband[6];
	u8 bw_2g4;		/* 0=20/40M, 1=20M, 2=20/40/80M */
	u8 bw_5g;
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_cmd_set_domain_info) == 56);

/* CID_SCAN_REQ_V2 (0x03) — 1188 bytes (EXACT 2B hole at +894..895!) */
struct mtk_param_ssid {
	__le32 ssid_len;
	u8 ssid[32];
} __packed;

struct mtk_channel_info {
	u8 band;		/* 1=2G4, 2=5G */
	u8 ch_num;
} __packed;

struct mtk_cmd_scan_req_v2 {
	u8 seq_num;
	u8 bss_idx;
	u8 scan_type;		/* 0=passive, 1=active */
	u8 ssid_type;		/* BIT0=wildcard, BIT2=specified */
	u8 ssid_num;
	u8 num_probe_req;
	u8 scn_func_mask;
	u8 version;		/* 1 */
	struct mtk_param_ssid ssid[4];
	__le16 probe_delay_us;
	__le16 ch_dwell_ms;
	__le16 timeout_ms;
	u8 ch_type;		/* 4=SPECIFIED */
	u8 ch_list_num;
	struct mtk_channel_info ch_list[32];
	__le16 ie_len;
	u8 ie[600];
	u8 ch_list_ext_num;
	u8 ssid_ext_num;
	__le16 ch_min_dwell_ms;
	struct mtk_channel_info ch_list_ext[32];
	u8 __pad_hole_894[2];	/* pahole-verified alignment hole */
	struct mtk_param_ssid ssid_ext[6];
	u8 bssid[6];
	u8 random_mac[6];
	u8 ext_bssid[4][6];
	u8 short_ssid_num;
	u8 bssid_match_ch[4];
	u8 bssid_match_ssid_ind[4];
	u8 pad3[31];
} __packed;

static_assert(sizeof(struct mtk_cmd_scan_req_v2) == 1188);
static_assert(offsetof(struct mtk_cmd_scan_req_v2, ssid_ext) == 896);

/* CID_SCAN_CANCEL (0x1B) — 4 bytes */
struct mtk_cmd_scan_cancel {
	u8 seq_num;
	u8 is_ext_ch;
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_cmd_scan_cancel) == 4);

/* CID_CH_PRIVILEGE (0x1C) & EID_CH_PRIVILEGE (0x10) — 24 bytes */
#define MTK_CH_PRIV_ACT_REQ		0
#define MTK_CH_PRIV_ACT_ABORT		1
#define MTK_CH_PRIV_REQ_JOIN		0
#define MTK_CH_PRIV_REQ_ROC		1
#define MTK_CH_PRIV_REQ_OFFCH_TX	2
#define MTK_CH_PRIV_REQ_GO_START_BSS	3
#define MTK_DBDC_BAND_AUTO		4

struct mtk_cmd_ch_privilege {
	u8 bss_idx;
	u8 token_id;
	u8 action;		/* CMD: 0=REQ, 1=ABORT | EVT status: 0=GRANT */
	u8 primary_ch;
	u8 rf_sco;		/* 0=SCN, 1=SCA, 3=SCB */
	u8 rf_band;		/* 1=2G4, 2=5G */
	u8 rf_ch_width;		/* 0=20/40, 1=80 */
	u8 rf_s1;
	u8 rf_s2;
	u8 req_type;
	u8 dbdc_band;		/* 4=AUTO */
	u8 rsv0;
	__le32 max_interval_ms;
	u8 rsv1[8];
} __packed;

static_assert(sizeof(struct mtk_cmd_ch_privilege) == 24);

/* CID_BSS_ACTIVATE_CTRL (0x11) — 12 bytes */
#define MTK_NET_TYPE_AIS		0
#define MTK_NET_TYPE_P2P		1

struct mtk_cmd_bss_activate_ctrl {
	u8 bss_idx;
	u8 active;
	u8 net_type;
	u8 own_mac_idx;
	u8 bss_mac[6];
	u8 bmc_wlan_idx;
	u8 rsv;
} __packed;

static_assert(sizeof(struct mtk_cmd_bss_activate_ctrl) == 12);

/* CID_SET_BSS_RLM_PARAM (0x19) — 22 bytes */
struct mtk_cmd_bss_rlm_param {
	u8 bss_idx;
	u8 rf_band;
	u8 primary_ch;
	u8 rf_sco;
	u8 erp_protect;
	u8 ht_protect;
	u8 gf_op_mode;
	u8 tx_rifs;
	__le16 ht_op_info3;
	__le16 ht_op_info2;
	u8 ht_op_info1;
	u8 short_preamble;
	u8 short_slot;
	u8 vht_cw;
	u8 vht_s1;
	u8 vht_s2;
	__le16 vht_basic_mcs;
	u8 tx_nss;
	u8 rx_nss;
} __packed;

static_assert(sizeof(struct mtk_cmd_bss_rlm_param) == 22);

/* CID_SET_BSS_INFO (0x12) — 116 bytes */
#define MTK_MEDIA_CONNECTED		0
#define MTK_MEDIA_DISCONNECTED		1
#define MTK_OP_MODE_INFRA		0
#define MTK_OP_MODE_IBSS		1
#define MTK_OP_MODE_AP			2
#define MTK_OP_MODE_P2P_DEV		3

#define MTK_AUTH_MODE_OPEN		0
#define MTK_AUTH_MODE_WPA2_PSK		7

#define MTK_ENC_STATUS_WEP		0
#define MTK_ENC_STATUS_DISABLED		1
#define MTK_ENC_STATUS_CCMP		6

#define MTK_PHY_TYPE_BIT_HR_DSSS	BIT(0)
#define MTK_PHY_TYPE_BIT_ERP		BIT(1)
#define MTK_PHY_TYPE_BIT_OFDM		BIT(3)
#define MTK_PHY_TYPE_BIT_HT		BIT(4)
#define MTK_PHY_TYPE_BIT_VHT		BIT(5)

/* Rate-set bitmasks (bits 0..3 = CCK 1..11M, bits 6..13 = OFDM 6..54M) */
#define MTK_RATE_SET_2G			0x3FCF
#define MTK_RATE_SET_5G			0x3FC0
#define MTK_BASIC_RATE_SET_2G		0x000F
#define MTK_BASIC_RATE_SET_5G		0x0540

struct mtk_cmd_set_bss_info {
	u8 bss_idx;
	u8 conn_state;
	u8 op_mode;
	u8 ssid_len;
	u8 ssid[32];
	u8 bssid[6];
	u8 is_qbss;
	u8 version;
	__le16 op_rate_set;
	__le16 basic_rate_set;
	u8 ap_sta_rec_idx;
	u8 pad0;
	__le16 default_fixed_rate;
	u8 non_ht_basic_phy;
	u8 auth_mode;
	u8 enc_status;
	u8 phy_type_set;
	u8 wapi_mode;
	u8 is_ap_mode;
	u8 bmc_wlan_idx;
	u8 hidden_ssid_mode;
	u8 disconnect_detect_th;
	u8 iot_ap_act;
	u8 pad1[2];
	__le32 priv_data;
	struct mtk_cmd_bss_rlm_param rlm;
	u8 dbdc_band;
	u8 wmm_set;
	u8 dbdc_action;
	u8 nss;
	u8 pad2[2];
	u8 he_op_params[3];
	u8 bss_color;
	__le16 he_basic_mcs;
	u8 max_bssid_ind;
	u8 mbssid_idx;
	u8 pad3[12];
} __packed;

static_assert(sizeof(struct mtk_cmd_set_bss_info) == 116);

/* CID_UPDATE_STA_RECORD (0x13) — 168 bytes (EXACT 2B hole at +78..79!) */
#define MTK_STA_TYPE_LEGACY_AP		0x41
#define MTK_STA_TYPE_LEGACY_CLIENT	0x21
#define MTK_STA_STATE_1			0
#define MTK_STA_STATE_2			1
#define MTK_STA_STATE_3			2

struct mtk_cmd_update_sta_record {
	u8 sta_idx;
	u8 sta_type;
	u8 mac_addr[6];
	__le16 assoc_id;
	__le16 listen_interval;
	u8 bss_idx;
	u8 desired_phy_type_set;
	__le16 desired_non_ht_rate_set;
	__le16 bss_basic_rate_set;
	u8 is_qos;
	u8 is_uapsd;
	u8 sta_state;
	u8 mcs_set;
	u8 sup_mcs32;
	u8 version;		/* 1 */
	u8 rx_mcs_bitmask[10];
	__le16 rx_highest_rate;
	__le32 tx_rate_info;
	__le16 ht_cap_info;
	__le16 ht_ext_cap;
	__le32 tx_bf_cap;
	u8 ampdu_param;
	u8 asel_cap;
	u8 rcpi;
	u8 need_resp;
	u8 uapsd_ac;
	u8 uapsd_sp;
	u8 wlan_idx;
	u8 bmc_wlan_idx;
	__le32 vht_cap_info;
	__le16 vht_rx_mcs_map;
	__le16 vht_rx_highest_rate;
	__le16 vht_tx_mcs_map;
	__le16 vht_tx_highest_rate;
	u8 rts_policy;
	u8 vht_op_mode;
	u8 traffic_data_type;
	u8 tx_gf_mode;
	u8 tx_sgi_mode;
	u8 tx_stbc_mode;
	__le16 default_fixed_rate;
	u8 tx_ampdu;
	u8 rx_ampdu;
	u8 __pad_hole_78[2];	/* pahole-verified alignment hole */
	__le32 fixed_phy_rate;
	__le16 max_link_speed;
	__le16 min_link_speed;
	__le32 flags;
	u8 tx_ba_size;
	u8 rx_ba_size;
	u8 ba_rsv[2];
	__le16 pfmu_id;		/* 0xFFFF on 1x1 */
	u8 su_mu;
	u8 etxbf_cap;
	u8 txbf_rsv[25];
	u8 pad1[3];
	u8 tx_amsdu_in_ampdu;
	u8 rx_amsdu_in_ampdu;
	u8 pad2[2];
	__le32 tx_max_amsdu_in_ampdu_len;
	u8 pad4[32];
} __packed;

static_assert(sizeof(struct mtk_cmd_update_sta_record) == 168);
static_assert(offsetof(struct mtk_cmd_update_sta_record, fixed_phy_rate) == 80);

/* CID_REMOVE_STA_RECORD (0x14) — 4 bytes */
#define MTK_STA_REC_ACT_STA		0
#define MTK_STA_REC_ACT_BSS		1

struct mtk_cmd_remove_sta_record {
	u8 action_type;
	u8 sta_idx;
	u8 bss_idx;
	u8 rsv;
} __packed;

static_assert(sizeof(struct mtk_cmd_remove_sta_record) == 4);

/* PM BSS commands (0x15 / 0x16 / 0x17) */
struct mtk_cmd_pm_bss_created {
	u8 bss_idx;
	u8 dtim_period;
	__le16 beacon_interval;
	__le16 atim_window;
	u8 rsv[2];
} __packed;

struct mtk_cmd_pm_bss_connected {
	u8 bss_idx;
	u8 dtim_period;
	__le16 assoc_id;
	__le16 beacon_interval;
	__le16 atim_window;
	u8 is_uapsd;
	u8 bmp_delivery_ac;
	u8 bmp_trigger_ac;
	u8 rsv;
} __packed;

struct mtk_cmd_pm_bss_abort {
	u8 bss_idx;
	u8 rsv[3];
} __packed;

static_assert(sizeof(struct mtk_cmd_pm_bss_created) == 8);
static_assert(sizeof(struct mtk_cmd_pm_bss_connected) == 12);
static_assert(sizeof(struct mtk_cmd_pm_bss_abort) == 4);

/* CID_UPDATE_WMM_PARMS (0x1D) — 44 bytes */
struct mtk_ac_que_parms {
	__le16 cw_min;		/* actual value, e.g. 15, NOT log2 */
	__le16 cw_max;		/* actual value, e.g. 1023 */
	__le16 txop_limit;	/* 32 us units */
	__le16 aifsn;
	u8 guard_time;
	u8 is_acm;
} __packed;

struct mtk_cmd_update_wmm_parms {
	struct mtk_ac_que_parms ac[4];	/* 0=BE, 1=BK, 2=VI, 3=VO */
	u8 bss_idx;
	u8 is_qbss;
	u8 wmm_set;
	u8 rsv;
} __packed;

static_assert(sizeof(struct mtk_cmd_update_wmm_parms) == 44);

/* CID_UPDATE_BEACON_CONTENT (0x18) — max 608 bytes (IEs only!) */
#define MTK_BCN_UPD_ALL			1
#define MTK_BCN_UPD_DELETE_ALL		2

struct mtk_cmd_beacon_update {
	u8 update_method;
	u8 bss_idx;
	u8 rsv[2];
	__le16 capability;
	__le16 ie_len;
	u8 ie[600];
} __packed;

static_assert(sizeof(struct mtk_cmd_beacon_update) == 608);

/* CID_TX_AMPDU (0x1F) — 4 bytes */
struct mtk_cmd_tx_ampdu {
	u8 enable;
	u8 apply;
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_cmd_tx_ampdu) == 4);

/* CID_SET_DBDC_PARMS (0x28) — 36 bytes */
struct mtk_cmd_dbdc_setting {
	u8 dbdc_en;
	u8 wmm_band_bitmap;
	u8 update_next_ch_req;
	u8 pad0;
	u8 cmd_ver;
	u8 pad1;
	__le16 cmd_len;
	u8 primary_ch;
	u8 wmm_que_idx;
	u8 pad2[26];
} __packed;

static_assert(sizeof(struct mtk_cmd_dbdc_setting) == 36);

/* CID_ADD_REMOVE_KEY (0x07) — 64 bytes */
enum mtk_cipher_suite {
	MTK_CIPHER_NONE		= 0,
	MTK_CIPHER_WEP40	= 1,
	MTK_CIPHER_TKIP		= 2,
	MTK_CIPHER_CCMP		= 4,
	MTK_CIPHER_WEP104	= 5,
	MTK_CIPHER_BIP		= 6,
	MTK_CIPHER_CCMP_256	= 10,
	MTK_CIPHER_GCMP_128	= 11,
	MTK_CIPHER_GCMP_256	= 12,
};

struct mtk_cmd_key {
	u8 add_remove;		/* 1=Add, 0=Remove */
	u8 tx_key;
	u8 key_type;		/* 1=Pairwise, 0=Group */
	u8 is_authenticator;
	u8 peer_addr[6];
	u8 bss_idx;
	u8 alg_id;		/* enum mtk_cipher_suite */
	u8 key_id;		/* BIP 4/5 MUST remap to 3 */
	u8 key_len;
	u8 wlan_idx;		/* BIP MUST use bss_idx (0..3) */
	u8 mgmt_protection;
	u8 key_material[32];
	u8 key_rsc[16];
} __packed;

static_assert(sizeof(struct mtk_cmd_key) == 64);

/* CID_SET_SUSPEND_MODE (0x58) — 68 bytes */
struct mtk_cmd_suspend_mode {
	u8 bss_idx;
	u8 enable;
	u8 mdtim;
	u8 rsv1;
	u8 rsv2[64];
} __packed;

static_assert(sizeof(struct mtk_cmd_suspend_mode) == 68);

/* CID_SET_WOWLAN (0x4A) — 228 bytes (uses 12B mtk_cmd_wake_hif!) */
#define MTK_WOW_REQ_START		1
#define MTK_WOW_REQ_STOP		2
#define MTK_WOW_DETECT_MAGIC		BIT(0)
#define MTK_WOW_DETECT_PHONE_SUSPEND	BIT(2)
#define MTK_WOW_DETECT_DISASSOC		BIT(3)
#define MTK_WOW_DETECT_BCN_LOST		BIT(4)
#define MTK_WOW_FF_DROP_ALL		BIT(0)
#define MTK_WOW_FF_MAGIC		BIT(1)
#define MTK_WOW_FF_ALLOW_1X		BIT(5)
#define MTK_WOW_FF_ALLOW_ARP_REQ2ME	BIT(6)

struct mtk_cmd_wake_hif {
	u8 wakeup_hif;
	u8 gpio_pin;
	u8 trigger_lvl;
	u8 rsv1;
	__le32 gpio_interval;
	u8 rsv2[4];
} __packed;

struct mtk_wow_port {
	u8 ipv4_udp_cnt;
	u8 ipv4_tcp_cnt;
	u8 ipv6_udp_cnt;
	u8 ipv6_tcp_cnt;
	__le16 ipv4_udp[20];
	__le16 ipv4_tcp[20];
	__le16 ipv6_udp[20];
	__le16 ipv6_tcp[20];
} __packed;

struct mtk_cmd_wowlan_param {
	u8 cmd;
	u8 detect_type;
	__le16 filter_flag;
	u8 scenario_id;
	u8 block_cnt;
	u8 rsv1[2];
	struct mtk_cmd_wake_hif wake_hif[2];
	struct mtk_wow_port wow_port;
	u8 rsv2[32];
} __packed;

static_assert(sizeof(struct mtk_cmd_wake_hif) == 12);
static_assert(sizeof(struct mtk_cmd_wowlan_param) == 228);

/* CID_SET_PF_CAPABILITY (0x59) — 336 bytes (4 explicit alignment holes!) */
struct mtk_cmd_pf_cap {
	u8 cmd;
	u8 __pad_1;
	__le16 packet_cap_type;
	u8 rsv1;
	u8 __pad_5[3];
	__le32 pf_type;
	__le32 func_select;
	__le32 enable;
	u8 bssid;
	u8 __pad_21;
	__le16 enable_bits;
	u8 rsv5;
	u8 dtim_enable;
	u8 dtim_value;
	u8 rsv2[2];
	u8 __pad_29[3];
	__le32 index;
	__le32 offset;
	__le32 feature_bits;
	__le32 resv;
	__le32 pattern_len;
	__le32 mask[4];
	__le32 pattern[32];
	__le32 filter_id;
	__le32 packet_type;
	__le32 coalesce_op;
	u8 field_len;
	u8 compare_op;
	u8 field_id;
	u8 rsv3;
	__le32 pattern3[4];
	__le32 addr_type;
	__le32 tcp_src_port;
	__le32 tcp_dst_port;
	__le32 src_ip[4];
	__le32 dst_ip[4];
	u8 rsv4[64];
} __packed;

static_assert(sizeof(struct mtk_cmd_pf_cap) == 336);
static_assert(offsetof(struct mtk_cmd_pf_cap, index) == 32);

/* CID_SET_MONITOR (0xFC) — 16 bytes */
struct mtk_cmd_monitor_set {
	u8 enable;
	u8 band;
	u8 pri_ch;
	u8 sco;
	u8 ch_width;
	u8 ch_s1;
	u8 ch_s2;
	u8 band_idx;
	__le16 aid;
	u8 drop_fcs_err;
	u8 rsv[5];
} __packed;

static_assert(sizeof(struct mtk_cmd_monitor_set) == 16);

/* Key Events */
struct mtk_evt_activate_sta_rec {
	u8 mac_addr[6];
	u8 sta_rec_idx;
	u8 bss_idx;
} __packed;

struct mtk_evt_tx_done {
	u8 pkt_seq;
	u8 status;		/* 0=SUCCESS */
	__le16 sn;
	u8 wlan_idx;
	u8 tx_cnt;
	__le16 tx_rate;
	u8 flag;
	u8 tid;
	u8 rsv0[2];
	u8 bw;
	u8 rsv1[3];
	__le32 tx_delay;
	__le32 timestamp;
	u8 rsv2[4];
	u8 raw_txs[28];
	u8 pad[32];
} __packed;

struct mtk_evt_add_pkey_done {
	u8 bss_idx;
	u8 rsv;
	u8 sta_addr[6];
} __packed;

struct mtk_evt_bss_bcn_timeout {
	u8 bss_idx;
	u8 reason_code;
	u8 rsv[2];
} __packed;

static_assert(sizeof(struct mtk_evt_activate_sta_rec) == 8);
static_assert(sizeof(struct mtk_evt_tx_done) == 88);
static_assert(sizeof(struct mtk_evt_add_pkey_done) == 8);
static_assert(sizeof(struct mtk_evt_bss_bcn_timeout) == 4);

#endif /* __MTK_WIFI_MCU_H__ */
