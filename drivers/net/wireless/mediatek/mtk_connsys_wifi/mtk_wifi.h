/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 (SOC2_2) In-Tree mac80211 Wi-Fi Driver Core Definitions
 */

#ifndef __MTK_WIFI_H__
#define __MTK_WIFI_H__

#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/if_ether.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <linux/soc/mediatek/mtk_connsys.h>
#include <net/mac80211.h>

#include "mtk_wifi_mcu.h"
#include "mtk_wifi_regs.h"

#define MTK_WIFI_MAX_BSS		4
#define MTK_WIFI_MAX_WTBL		32
#define MTK_WIFI_WTBL_BIP_RESERVE	4	/* 0..3 reserved for BIP/IGTK */
#define MTK_WIFI_WTBL_INVALID		0xFF

#define MTK_WIFI_TX_RING_SIZE		512
#define MTK_WIFI_RX0_RING_SIZE		512
#define MTK_WIFI_RX1_RING_SIZE		16
#define MTK_WIFI_CMD_BUF_SIZE		4096
#define MTK_WIFI_RX0_BUF_SIZE		2352
#define MTK_WIFI_RX1_BUF_SIZE		3840
#define MTK_WIFI_MSDU_TOKEN_NUM		1536
#define MTK_WIFI_MSDU_BUF_SIZE		1600
#define MTK_WIFI_NVRAM_SIZE		2048
#define MTK_WIFI_NVRAM_MAC_OFF		0x004
#define MTK_WIFI_MAX_PID		127

#define MTK_WIFI_HOST_STATUS_SUSPEND	0x11111111U
#define MTK_WIFI_HOST_STATUS_RESUME	0x22222222U

enum mtk_wifi_sw_tx_ring {
	MTK_TXQ_DATA0	= 0,
	MTK_TXQ_DATA1	= 1,
	MTK_TXQ_CMD	= 2,
	MTK_TXQ_FWDL	= 3,
	MTK_TXQ_NUM
};

struct mtk_wifi_emi_pool {
	phys_addr_t phys;
	void *virt;
	size_t size;
	size_t offset;
	bool from_dma_coherent;
	dma_addr_t dma_handle;
};

struct mtk_wifi_tx_ring {
	u32 hw_idx;
	u32 cnt;
	u32 cidx;
	u32 didx;
	struct mtk_pdma_txd *desc;
	phys_addr_t desc_phys;
	void *bufs;		/* for CMD/FWDL rings */
	phys_addr_t bufs_phys;
	u32 buf_size;
	spinlock_t lock;
};

struct mtk_wifi_rx_ring {
	u32 hw_idx;
	u32 cnt;
	u32 cidx;
	struct mtk_pdma_rxd *desc;
	phys_addr_t desc_phys;
	void *bufs;
	phys_addr_t bufs_phys;
	u32 buf_size;
	spinlock_t lock;
};

struct mtk_wifi_msdu_token {
	void *virt;
	phys_addr_t phys;
	struct sk_buff *skb;
	bool in_use;
};

struct mtk_wifi_vif {
	struct ieee80211_vif *vif;
	u8 bss_idx;
	u8 omac_idx;
	u8 bmc_wlan_idx;
	u8 wmm_set;
	bool active;
	bool connected;
	bool ch_priv_active;
	u8 ch_priv_token;
	u8 ap_sta_idx;
	u8 bssid[ETH_ALEN];
	struct mtk_ac_que_parms wmm[4];
};

struct mtk_wifi_sta {
	struct ieee80211_sta *sta;
	u8 sta_idx;
	u8 wlan_idx;
	u8 bss_idx;
	bool valid;
};

struct mtk_wifi_dev {
	struct device *dev;
	struct platform_device *pdev;
	struct ieee80211_hw *hw;
	struct mtk_connsys_dev *connsys;

	void __iomem *csr_base;
	int irq;
	bool irq_enabled;
	bool irq_wake_enabled;

	struct mtk_wifi_emi_pool pool;
	struct mtk_wifi_tx_ring tx_rings[MTK_TXQ_NUM];
	struct mtk_wifi_rx_ring rx_rings[2];

	/* MSDU Cut-Through Token Pool */
	spinlock_t token_lock;
	struct mtk_wifi_msdu_token tokens[MTK_WIFI_MSDU_TOKEN_NUM];
	u16 free_tokens[MTK_WIFI_MSDU_TOKEN_NUM];
	u32 free_token_cnt;
	bool tx_queues_stopped;

	/* Mgmt TX status PID table (1..MTK_WIFI_MAX_PID) */
	spinlock_t pid_lock;
	struct sk_buff *pid_skbs[MTK_WIFI_MAX_PID + 1];
	u8 next_pid;

	/* Low-Power Ownership handshake */
	struct mutex lp_lock;
	bool fw_own;
	int lp_refcnt;

	/* MCU Command / Event Synchronization */
	struct mutex mcu_lock;
	atomic_t mcu_seq;
	struct completion mcu_comp;
	u8 mcu_wait_seq;
	u8 mcu_wait_eid;
	bool mcu_waiting;
	u8 mcu_resp[2048];
	size_t mcu_resp_len;

	/* Specialized async firmware completions */
	struct completion ch_priv_comp;
	u8 ch_priv_wait_token;
	int ch_priv_status;

	struct completion sta_act_comp;
	struct completion pkey_comp;

	/* Capabilities & Calibration */
	u8 mac_addr[ETH_ALEN];
	u8 hw_bssid_num;
	u8 wmm_set_num;
	u8 wtbl_entry_num;
	u8 default_wlan_idx;
	u32 host_status_emi_off;
	bool cap_vht;
	bool cap_5g;
	bool nvram_loaded;
	u8 nvram_buf[MTK_WIFI_NVRAM_SIZE];

	/* Resource bitmaps & active interfaces */
	struct mutex state_lock;
	unsigned long bss_bitmap;
	unsigned long wtbl_bitmap;
	struct mtk_wifi_vif *vifs[MTK_WIFI_MAX_BSS];
	struct mtk_wifi_sta *wtbl_stas[MTK_WIFI_MAX_WTBL];

	/* Scan & ROC tracking */
	bool scanning;
	u8 scan_seq;
	bool roc_active;
	u8 roc_bss_idx;
	u8 roc_token;
	struct delayed_work roc_work;

	/* Hardware lifecycle & CONNSYS coordination */
	bool hw_started;
	bool hw_registered;
	bool fw_running;
	bool suspended;
	bool wowlan_active;
	u32 rx_filter;
	struct workqueue_struct *wq;
	struct work_struct init_work;
	struct work_struct reset_work;
	struct notifier_block reset_nb;

	struct ieee80211_supported_band sband_2g;
	struct ieee80211_supported_band sband_5g;
};

/* Global module options */
extern bool mtk_wifi_vht_enable;

/* CSR helpers */
static inline u32 mtk_wf_rr(struct mtk_wifi_dev *wf, u32 off)
{
	return readl(wf->csr_base + off);
}

static inline void mtk_wf_wr(struct mtk_wifi_dev *wf, u32 off, u32 val)
{
	writel(val, wf->csr_base + off);
}

static inline void mtk_wf_rmw(struct mtk_wifi_dev *wf, u32 off,
			      u32 mask, u32 val)
{
	u32 tmp = readl(wf->csr_base + off);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, wf->csr_base + off);
}

/* mtk_wifi_dma.c */
int mtk_wifi_dma_alloc_pool(struct mtk_wifi_dev *wf);
void mtk_wifi_dma_free_pool(struct mtk_wifi_dev *wf);
int mtk_wifi_lp_own_get(struct mtk_wifi_dev *wf);
void mtk_wifi_lp_own_put(struct mtk_wifi_dev *wf);
void mtk_wifi_dmashdl_init(struct mtk_wifi_dev *wf);
int mtk_wifi_pdma_init(struct mtk_wifi_dev *wf, bool reset_hif);
void mtk_wifi_pdma_enable(struct mtk_wifi_dev *wf, bool en);
void mtk_wifi_pdma_fwdl_bypass(struct mtk_wifi_dev *wf, bool en);
int mtk_wifi_tx_ring_submit_raw(struct mtk_wifi_dev *wf,
				enum mtk_wifi_sw_tx_ring qid,
				const void *data, size_t len);
int mtk_wifi_token_alloc(struct mtk_wifi_dev *wf, struct sk_buff *skb);
void mtk_wifi_token_free(struct mtk_wifi_dev *wf, u16 token_id, bool tx_ok);
void mtk_wifi_tokens_flush(struct mtk_wifi_dev *wf);
int mtk_wifi_tx_ring_submit_cut_through(struct mtk_wifi_dev *wf,
					enum mtk_wifi_sw_tx_ring qid,
					u16 token_id);
int mtk_wifi_rx1_poll_once(struct mtk_wifi_dev *wf, void *dst, size_t max_len,
			   size_t *out_len, unsigned int timeout_ms);
void mtk_wifi_irq_enable(struct mtk_wifi_dev *wf, bool en);
irqreturn_t mtk_wifi_irq_thread(int irq, void *data);

/* mtk_wifi_fwdl.c */
int mtk_wifi_download_fw(struct mtk_wifi_dev *wf);

/* mtk_wifi_mcu.c */
int mtk_wifi_mcu_send_cmd(struct mtk_wifi_dev *wf, u8 cid, bool set_cmd,
			  const void *payload, size_t len,
			  bool wait_resp, u8 expect_eid,
			  void *resp_buf, size_t resp_sz, size_t *resp_len);
void mtk_wifi_mcu_handle_event(struct mtk_wifi_dev *wf,
			       const u8 *buf, size_t len);
int mtk_wifi_mcu_boot_init(struct mtk_wifi_dev *wf);
int mtk_wifi_mcu_set_rx_filter(struct mtk_wifi_dev *wf, u32 filter);
int mtk_wifi_mcu_bss_activate(struct mtk_wifi_dev *wf,
			      struct mtk_wifi_vif *mvif, bool active);
int mtk_wifi_mcu_set_bss_info(struct mtk_wifi_dev *wf,
			      struct mtk_wifi_vif *mvif,
			      struct ieee80211_bss_conf *info,
			      bool connected);
int mtk_wifi_mcu_update_sta(struct mtk_wifi_dev *wf,
			    struct mtk_wifi_vif *mvif,
			    struct mtk_wifi_sta *msta,
			    struct ieee80211_sta *sta, u8 sta_state);
int mtk_wifi_mcu_remove_sta(struct mtk_wifi_dev *wf, u8 action,
			    u8 sta_idx, u8 bss_idx);
int mtk_wifi_mcu_ch_privilege(struct mtk_wifi_dev *wf, u8 bss_idx,
			      struct cfg80211_chan_def *chandef,
			      u8 req_type, u32 dur_ms, u8 *token_out);
int mtk_wifi_mcu_ch_privilege_abort(struct mtk_wifi_dev *wf, u8 bss_idx,
				    u8 token);
int mtk_wifi_mcu_pm_bss_connected(struct mtk_wifi_dev *wf,
				  struct mtk_wifi_vif *mvif,
				  struct ieee80211_bss_conf *info);
int mtk_wifi_mcu_pm_bss_created(struct mtk_wifi_dev *wf,
				struct mtk_wifi_vif *mvif,
				struct ieee80211_bss_conf *info);
int mtk_wifi_mcu_pm_bss_abort(struct mtk_wifi_dev *wf, u8 bss_idx);
int mtk_wifi_mcu_update_wmm(struct mtk_wifi_dev *wf,
			    struct mtk_wifi_vif *mvif);
int mtk_wifi_mcu_update_beacon(struct mtk_wifi_dev *wf,
			       struct mtk_wifi_vif *mvif,
			       struct sk_buff *bcn);
int mtk_wifi_mcu_set_key(struct mtk_wifi_dev *wf, enum set_key_cmd cmd,
			 struct mtk_wifi_vif *mvif, struct mtk_wifi_sta *msta,
			 struct ieee80211_key_conf *key);
int mtk_wifi_mcu_scan_start(struct mtk_wifi_dev *wf, struct mtk_wifi_vif *mvif,
			    struct cfg80211_scan_request *req);
int mtk_wifi_mcu_scan_cancel(struct mtk_wifi_dev *wf);
int mtk_wifi_mcu_set_ps_profile(struct mtk_wifi_dev *wf, u8 bss_idx,
				u8 profile);
int mtk_wifi_mcu_set_suspend(struct mtk_wifi_dev *wf, u8 bss_idx,
			     bool suspend);
int mtk_wifi_mcu_set_wowlan(struct mtk_wifi_dev *wf,
			    struct cfg80211_wowlan *wow, bool start);
int mtk_wifi_mcu_power_off(struct mtk_wifi_dev *wf);
void mtk_wifi_fill_rlm_from_chandef(struct mtk_cmd_bss_rlm_param *rlm,
				    u8 bss_idx,
				    const struct cfg80211_chan_def *chandef);

/* mtk_wifi_txrx.c */
void mtk_wifi_tx_frame(struct mtk_wifi_dev *wf,
		       struct ieee80211_sta *sta, struct sk_buff *skb);
void mtk_wifi_handle_tx_done(struct mtk_wifi_dev *wf,
			     const struct mtk_evt_tx_done *ev);
void mtk_wifi_handle_rx_buf(struct mtk_wifi_dev *wf, int ring_idx,
			    const u8 *buf, size_t len);
void mtk_wifi_pid_flush(struct mtk_wifi_dev *wf);

#endif /* __MTK_WIFI_H__ */
