/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 CCCI cellular modem transport definitions.
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#ifndef __MTK_CCCI_H__
#define __MTK_CCCI_H__

#include <linux/atomic.h>
#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/ratelimit.h>
#include <linux/rcupdate.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/notifier.h>
#include <linux/types.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define MTK_CCCI_AUX_MODNAME		"mtk_ccci_soc"
#define MTK_CCCI_WWAN_AUX_NAME		"wwan"
#define MTK_CCCI_WWAN_AUX_ID		MTK_CCCI_AUX_MODNAME "." MTK_CCCI_WWAN_AUX_NAME

/* EL3 / BL31 SiP SMC sub-commands (verified on MT6789 BL31) */

#define MTK_CCCI_SMC_CLOCK_REQ		5
#define MTK_CCCI_SMC_POWER_CONFIG	6
#define MTK_CCCI_SMC_FLIGHT_MODE_SET	7
#define MTK_CCCI_SMC_SCP_CLK_SET_DONE	13

#define MTK_CCCI_PWR_KERNEL_BOOT_UP	0
#define MTK_CCCI_PWR_CHECK_FLAG		2
#define MTK_CCCI_PWR_CHECK_DONE		3
#define MTK_CCCI_PWR_BOOT_STATUS	4

/* SPM SRCLKEN O1 write key and register offsets */
#define MTK_SPM_POWERON_CONFIG_EN	0x000
#define MTK_SPM_POWERON_CONFIG_KEY	0x0b160001
#define MTK_SPM_SRCLKEN_O1_REG		0x008

/* INFRACFG_AO CCIF0 hardware reset registers (MT6789 ccif_hw_reset_ver == 0) */
#define MTK_INFRA_AO_RST3_SET		0x150
#define MTK_INFRA_AO_RST3_CLR		0x154
#define MTK_INFRA_RST3_CCIF0_BIT	BIT(8)

/* CCIF0 SRAM bootup trace / MDSS_DBG footer magic ("rtbn") */
#define MTK_CCIF_RTBN_MAGIC		0x7274626eU

/* CCIF0/CCIF2 register offsets */
#define APCCIF_CON			0x000
#define APCCIF_BUSY			0x004
#define APCCIF_START			0x008
#define APCCIF_TCHNUM			0x00c
#define APCCIF_RCHNUM			0x010
#define APCCIF_ACK			0x014
#define APCCIF_IRQ0_MASK		0x020
#define APCCIF_IRQ1_MASK		0x024
#define APCCIF_CHDATA			0x100

#define MTK_CCIF_SRAM_SIZE		512
#define MTK_CCIF_QUEUE_NUM		16
#define MTK_CCIF_RINGQ_SRAM		15
#define MTK_CCIF_H2D_EX_ACK		(MTK_CCIF_RINGQ_SRAM + 1)
#define MTK_CCIF_D2H_EX_INIT		(MTK_CCIF_RINGQ_SRAM + 1)
#define MTK_CCIF_D2H_EX_INIT_DONE	(MTK_CCIF_RINGQ_SRAM + 2)
#define MTK_CCIF_D2H_EX_CLEARQ_DONE	(MTK_CCIF_RINGQ_SRAM + 3)
#define MTK_CCIF_D2H_EX_ALLQ_RESET	(MTK_CCIF_RINGQ_SRAM + 4)
#define MTK_CCIF_AP_MD_PEER_WAKEUP	(MTK_CCIF_RINGQ_SRAM + 5)
#define MTK_CCIF_AP_MD_SEQ_ERR		(MTK_CCIF_RINGQ_SRAM + 6)
#define MTK_CCIF_AP_MD_DATA_NOTIFY	(MTK_CCIF_RINGQ_SRAM + 8)
#define MTK_CCIF_DATA_QUEUE_MASK	0x00ff
#define MTK_CCIF_EXP_QUEUE_MASK		0xffff0000
#define MTK_CCIF_AUD_QUEUE		0
#define MTK_CCIF_RPC_QUEUE		1
#define MTK_CCIF_FS_QUEUE		4
#define MTK_CCIF_AT_QUEUE		5

/* MD exception overview (Gen95 v3 layout in SMEM_USER_RAW_MDSS_DBG) */
#define CCCI_SMEM_OFFSET_SEQERR		0x34U
#define MTK_CCCI_EE_VER_MASK		0xffff0000U
#define MTK_CCCI_EE_VER_MAGIC		0xab000000U
#define MTK_CCCI_EE_CORE_MAX		8
#define MTK_CCCI_EE_CLASS_ASSERT	0
#define MTK_CCCI_EE_CLASS_FATAL		1
#define MTK_CCCI_EE_CLASS_CUSTOM	2

/* CCCI header sequence / assert bits and channel limits */
#define MTK_CCCI_SEQ_MASK		GENMASK(14, 0)
#define MTK_CCCI_ASSERT_BIT		BIT(15)
#define MTK_CCCI_MAX_CH			256
#define MTK_CCCI_RX_BUF_SIZE		4096
/* CCCI_MTU (3456) + sizeof(mtk_ccci_header) (16) + sizeof(op_id) (4) */
#define MTK_CCCI_FS_MAX_PKT		3476U
#define MTK_CCCI_FS_RX_QUEUE_MAX	64U
#define MTK_CCCI_RPC_MAX_PKT		3476U
#define MTK_CCCI_RPC_RX_QUEUE_MAX	32U
#define MTK_CCCI_AUD_MAX_PKT		3476U
#define MTK_CCCI_AUD_RX_QUEUE_MAX	64U
#define MTK_CCCI_AT_MTU			3456U

/* CCCI logical channels */
#define CCCI_CH_CONTROL_RX		0
#define CCCI_CH_CONTROL_TX		1
#define CCCI_CH_SYSTEM_RX		2
#define CCCI_CH_SYSTEM_TX		3
#define CCCI_CH_PCM_RX			4
#define CCCI_CH_PCM_TX			5
#define CCCI_CH_UART2_RX		10
#define CCCI_CH_UART2_TX		12
#define CCCI_CH_FS_RX			14
#define CCCI_CH_FS_TX			15
#define CCCI_CH_RPC_RX			32
#define CCCI_CH_RPC_TX			33
#define CCCI_CH_IPC_RX			34
#define CCCI_CH_IPC_UART_RX		38
#define CCCI_CH_IMSA_DL			57
#define CCCI_CH_IMSDC_DL		59
#define CCCI_CH_STATUS_RX		67
#define CCCI_CH_STATUS_TX		68
#define CCCI_CH_IMSM_RX			169
#define CCCI_CH_WOA_RX			171

/* System channel (CCCI_CH_SYSTEM_RX) message IDs */
#define CCCI_SYS_MD_WDT_MONITOR		0x100U
#define CCCI_SYS_MD_SIM_TYPE		0x107U
#define CCCI_SYS_MD_TX_POWER		0x10cU
#define CCCI_SYS_MD_SW_MD1_TX_POWER_REQ	0x110U
#define CCCI_SYS_MD_RF_MAX_TEMP_SUB6	0x11cU
#define CCCI_SYS_MD_RF_ALL_TEMP_MMW	0x11dU
#define CCCI_SYS_MD_NR_BAND_ACTIVATE	0x120U

/* Control channel message IDs */
#define CCCI_MD_INIT_START_BOOT		0x0
#define CCCI_MD_EX			0x4
#define CCCI_DRV_VER_ERROR		0x5
#define CCCI_MD_EX_REC_OK		0x6
#define CCCI_MD_EX_PASS			0x8
#define CCCI_MD_INIT_CHK_ID		0x5555ffff

/* Runtime feature handshake patterns and types */
#define CCCI_MD_FEATURE_PATTERN		0x49434343 /* "ICCC" */
#define CCCI_AP_FEATURE_PATTERN		0x43434349 /* "CCCI" */
#define CCCI_FEATURE_COUNT		64
#define CCCI_RT_FEATURE_MAX		50

#define CCCI_FEAT_NOT_EXIST		0
#define CCCI_FEAT_NOT_SUPPORT		1
#define CCCI_FEAT_MUST_SUPPORT		2
#define CCCI_FEAT_OPTIONAL		3
#define CCCI_FEAT_BACKWARD_COMPAT	4

#define CCCI_FEAT_MASK(v)		((v) & 0x0f)
#define CCCI_FEAT_VER(v)		(((v) >> 4) & 0x0f)
#define CCCI_FEAT_PACK(m, ver)		(((m) & 0x0f) | (((ver) & 0x0f) << 4))

#define CCCI_SHM_SUPPORT_MULTI_MPU	2
#define CCCI_MD_CCMNI_MTU		0x00000df0
#define CCCI_MD_WMID_DEFAULT		0x00000039
#define CCCI_MD_DEFAULT_IMG_SIZE	0x01460ecc

/* Runtime feature IDs (Gen95 / MT6789) */
enum mtk_ccci_rt_feat_id {
	RT_FEAT_BOOT_INFO		= 0,
	RT_FEAT_EXCEPTION_SHM		= 1,
	RT_FEAT_CCIF_SHM		= 2,
	RT_FEAT_SMART_LOG_SHM		= 3,
	RT_FEAT_MD1MD3_SHM		= 4,
	RT_FEAT_MISC_DMA_REMAP		= 5,
	RT_FEAT_MISC_RTC_32K_LESS	= 6,
	RT_FEAT_MISC_RANDOM_SEED	= 7,
	RT_FEAT_MISC_GPS_COCLOCK	= 8,
	RT_FEAT_MISC_SBP_ID		= 9,
	RT_FEAT_MISC_CCCI		= 10,
	RT_FEAT_MISC_CLIB_TIME		= 11,
	RT_FEAT_MISC_C2K		= 12,
	RT_FEAT_MD_IMAGE_START		= 13,
	RT_FEAT_CCISM_SHM		= 14,
	RT_FEAT_CCB_SHM			= 15,
	RT_FEAT_DHL_RAW_SHM		= 16,
	RT_FEAT_DT_NETD_SHM		= 17,
	RT_FEAT_DT_USB_SHM		= 18,
	RT_FEAT_EE_AFTER_EPOF		= 19,
	RT_FEAT_AP_CCMNI_MTU		= 20,
	RT_FEAT_LWA_SHM			= 25,
	RT_FEAT_AUDIO_RAW_SHM		= 26,
	RT_FEAT_MULTI_MD_MPU		= 27,
	RT_FEAT_CCISM_EXP_SHM		= 28,
	RT_FEAT_MD_CONSYS_SHM		= 30,
	RT_FEAT_MD_USIP_SHM		= 31,
	RT_FEAT_MD_MTEE_ENABLE		= 32,
	RT_FEAT_AMMS_DRDI_COPY		= 45,
	RT_FEAT_MD_DATA_SMEM		= 49,
};

/* Advan X1 / MT6789 verified MD-view bases and NC/C-SMEM sub-region offsets */
#define MTK_MD_NC_SMEM_MD_BASE		0x40000000U
#define MTK_MD_C_SMEM_MD_BASE		0x48000000U

#define NC_OFF_MDCCCI_DBG		0x00800000U
#define NC_OFF_MDSS_DBG			0x00800800U
#define NC_SZ_MDSS_DBG			0x00003800U
#define NC_SZ_EE_TOTAL			0x00010000U
#define NC_OFF_RUNTIME_AP		0x0080e800U
#define NC_SZ_RUNTIME_AP		0x00000800U
#define NC_OFF_RUNTIME_MD		0x0080f000U
#define NC_SZ_RUNTIME_MD		0x00000800U
#define NC_OFF_DBM			0x0080fe00U
#define NC_SZ_DBM_BODY			160
#define NC_OFF_CCISM_SCP		0x00810000U
#define NC_SZ_CCISM_SCP			0x00008000U
#define NC_OFF_CCB_CTRL			0x00818000U
#define NC_SZ_CCB_CTRL			0x00001000U
#define NC_OFF_NETD			0x00819000U
#define NC_SZ_NETD			0x00002000U
#define NC_OFF_USB			0x0081b000U
#define NC_SZ_USB			0x00001000U
#define NC_OFF_AUDIO			0x0081c000U
#define NC_SZ_AUDIO			0x0000d000U
#define NC_OFF_CCISM_MCU		0x00829000U
#define NC_SZ_CCISM_MCU			0x000b4280U
#define NC_OFF_CCISM_MCU_EXP		0x008dd400U
#define NC_SZ_CCISM_MCU_EXP		0x0001e400U
#define NC_OFF_MD_DRDI			0x00900000U
#define NC_SZ_MD_DRDI			0x00010000U
#define NC_OFF_MD_DATA			0x00910000U
#define NC_SZ_MD_DATA			0x00500000U

#define C_OFF_CCB_DATA			0x00000000U
#define C_SZ_CCB_DATA			0x0017c000U
#define C_OFF_DHL_RAW			0x00200000U
#define C_SZ_DHL_RAW			0x01400000U
#define C_OFF_CONSYS			0x01600000U
#define C_SZ_CONSYS			0x00040000U
#define C_OFF_USIP			0x01640000U
#define C_SZ_USIP			0x00060000U

/* MediaTek SMEM user IDs emitted by stock LK in ccci_tag_mem */
enum mtk_ccci_smem_user_id {
	MTK_SMEM_USER_RAW_DBM		= 0,
	MTK_SMEM_USER_CCB_DHL		= 1,
	MTK_SMEM_USER_RAW_CCB_CTRL	= 4,
	MTK_SMEM_USER_RAW_DHL		= 5,
	MTK_SMEM_USER_RAW_NETD		= 7,
	MTK_SMEM_USER_RAW_USB		= 8,
	MTK_SMEM_USER_RAW_AUDIO		= 9,
	MTK_SMEM_USER_RAW_DFD		= 10,
	MTK_SMEM_USER_RAW_MDCCCI_DBG	= 12,
	MTK_SMEM_USER_RAW_MDSS_DBG	= 13,
	MTK_SMEM_USER_RAW_RUNTIME_DATA	= 14,
	MTK_SMEM_USER_RAW_FORCE_ASSERT	= 15,
	MTK_SMEM_USER_CCISM_SCP		= 16,
	MTK_SMEM_USER_CCISM_MCU		= 19,
	MTK_SMEM_USER_CCISM_MCU_EXP	= 20,
	MTK_SMEM_USER_RAW_MD_CONSYS	= 22,
	MTK_SMEM_USER_RAW_USIP		= 24,
	MTK_SMEM_USER_MD_DRDI		= 41,
	MTK_SMEM_USER_MD_DATA		= 42,
};

struct mtk_ccci_smem_region {
	u32 ap_off;
	u32 md_addr;
	u32 size;
};

struct mtk_ccci_smem_layout {
	struct mtk_ccci_smem_region mdccci_dbg;
	struct mtk_ccci_smem_region mdss_dbg;
	u32 ee_total_size;
	struct mtk_ccci_smem_region runtime_ap;
	struct mtk_ccci_smem_region runtime_md;
	struct mtk_ccci_smem_region dbm;
	struct mtk_ccci_smem_region ccism_scp;
	struct mtk_ccci_smem_region ccb_ctrl;
	struct mtk_ccci_smem_region netd;
	struct mtk_ccci_smem_region usb;
	struct mtk_ccci_smem_region audio;
	struct mtk_ccci_smem_region ccism_mcu;
	struct mtk_ccci_smem_region ccism_mcu_exp;
	struct mtk_ccci_smem_region md_drdi;
	struct mtk_ccci_smem_region md_data;
	struct mtk_ccci_smem_region ccb_data;
	struct mtk_ccci_smem_region dhl_raw;
	struct mtk_ccci_smem_region consys;
	struct mtk_ccci_smem_region usip;
	bool from_lk_tags;
};

#define MTK_CCCI_DBM_GUARD		0x44444444U
#define MTK_CCCI_CCB_GUARD_INIT		0xeeff0011U

struct mtk_ccci_ccb_hdr {
	u32 dl_guard_band;
	u32 dl_alloc_index;
	u32 dl_free_index;
	u32 dl_read_index;
	u32 dl_write_index;
	u32 dl_page_size;
	u32 dl_data_buffer_size;
	u32 dl_guard_band_e;
	u32 ul_guard_band;
	u32 ul_alloc_index;
	u32 ul_free_index;
	u32 ul_read_index;
	u32 ul_write_index;
	u32 ul_page_size;
	u32 ul_data_buffer_size;
	u32 ul_guard_band_e;
} __packed;

/* Ringbuf framing constants */
#define CCCI_RBF_HEADER_MAGIC		0xee0000eeU
#define CCCI_RBF_FOOTER_MAGIC		0xff0000ffU
#define CCCI_PKG_HEADER_MAGIC		0xaabbaabbU
#define CCCI_PKG_FOOTER_MAGIC		0xccddeeffU
#define CCCI_RBF_CTL_LEN		40U

struct mtk_ccci_header {
	u32 data[2];
	u16 channel;
	u16 seq_assert;
	u32 reserved;
} __packed;

struct mtk_ccci_md_query {
	u32 head_pattern;
	u8 feature_set[CCCI_FEATURE_COUNT];
	u32 tail_pattern;
	u8 reserved[152];
} __packed;

struct mtk_ccci_ap_query_v2_1 {
	u32 head_pattern;
	u8 feature_set[CCCI_FEATURE_COUNT];
	u32 share_memory_support;
	u32 ap_runtime_data_addr;
	u32 ap_runtime_data_size;
	u32 md_runtime_data_addr;
	u32 md_runtime_data_size;
	u32 noncached_mpu_start_addr;
	u32 noncached_mpu_total_size;
	u32 cached_mpu_start_addr;
	u32 cached_mpu_total_size;
	u32 reserve_addr[12];
	u32 tail_pattern;
} __packed;

struct mtk_ccci_sram_layout {
	struct mtk_ccci_header dl_header;
	struct mtk_ccci_md_query md_rt_data;
	struct mtk_ccci_header up_header;
	struct mtk_ccci_ap_query_v2_1 ap_rt_data;
} __packed;

struct mtk_ccci_rt_feature {
	u8 feature_id;
	u8 support_info;
	u8 reserved[2];
	u32 data_len;
} __packed;

struct mtk_ccci_rt_boot_info {
	u32 boot_channel;
	u32 booting_start_id;
	u32 boot_attributes;
	u32 boot_ready_id;
} __packed;

struct mtk_ccci_rt_shm {
	u32 addr;
	u32 size;
} __packed;

struct mtk_ccci_rt_misc {
	u32 feature[4];
} __packed;

struct mtk_ccci_ex_step_v3 {
	u32 step;
	u32 timestamp;
} __packed;

struct mtk_ccci_ex_assert_v3 {
	char filepath[256];
	u32 line_number;
	u32 para1;
	u32 para2;
	u32 para3;
	u32 lr;
} __packed;

struct mtk_ccci_ex_fatal_v3 {
	u32 code1;
	u32 code2;
	u32 code3;
	char offender[8];
	u8 is_cadefa_supported;
	u8 is_filename_supported;
	u8 error_section;
	u8 pad[5];
	u32 error_status;
	u32 error_sp;
	u32 error_pc;
	u32 error_lr;
	u32 error_address;
	u32 error_cause;
	char filename[224];
} __packed;

union mtk_ccci_ex_content_v3 {
	struct mtk_ccci_ex_fatal_v3 fatalerr;
	struct mtk_ccci_ex_assert_v3 assert;
} __packed;

struct mtk_ccci_ex_brief_v3 {
	u16 ex_type;
	u8 e_type_format;
	u8 maincontent_type;
	u8 elm_status;
	u8 system_info1;
	u8 system_info2;
	u8 pad;
	union mtk_ccci_ex_content_v3 info;
} __packed;

struct mtk_ccci_ex_reason_v3 {
	char core_name[11];
	u8 is_offender;
} __packed;

struct mtk_ccci_ex_overview_v3 {
	u32 overview_verno;
	u32 core_num;
	struct mtk_ccci_ex_reason_v3 main_reason[MTK_CCCI_EE_CORE_MAX];
	struct mtk_ccci_ex_brief_v3 ex_info;
	u32 mips_vpe_num;
	struct mtk_ccci_ex_step_v3 ex_step_logging[6];
	u32 ect_status;
	u32 cs_offending_core;
	u32 md32_offending_status;
	u32 pad;
	u32 core_offset[MTK_CCCI_EE_CORE_MAX];
} __packed;

struct mtk_ccci_ringbuf {
	void __iomem *base;
	u32 rx_len;
	u32 tx_len;
};

enum mtk_ccci_state {
	MTK_CCCI_STATE_INIT = 0,
	MTK_CCCI_STATE_PARKED,
	MTK_CCCI_STATE_BOOTING,
	MTK_CCCI_STATE_HS1_DONE,
	MTK_CCCI_STATE_READY,
	MTK_CCCI_STATE_EXCEPTION,
	MTK_CCCI_STATE_FAILED,
};

struct wwan_port;
struct mtk_ccci_cmux;
struct mtk_ccci_dev;
struct mtk_ccci_dpmaif;

struct mtk_ccci_aux_dev {
	struct auxiliary_device adev;
	struct mtk_ccci_dev *ccci;
};

struct mtk_ccci_wwan_ops {
	void (*at_rx)(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len);
	void (*smem_tx_irq)(struct mtk_ccci_dev *ccci);
	int (*dpmaif_start)(struct mtk_ccci_dev *ccci);
	void (*register_ports)(struct mtk_ccci_dev *ccci);
	void (*quiesce)(struct mtk_ccci_dev *ccci);
	int (*get_default_if_id)(struct mtk_ccci_dev *ccci);
	int (*set_default_if_id)(struct mtk_ccci_dev *ccci, u32 new_id);
	void (*set_irq_wake)(struct mtk_ccci_dev *ccci, bool on);
	void (*suspend)(struct mtk_ccci_dev *ccci);
	void (*resume)(struct mtk_ccci_dev *ccci);
};

struct mtk_ccci_dev {
	struct device *dev;
	void __iomem *md_rgu_base;
	void __iomem *ccif_ap_base;
	void __iomem *ccif_md_base;
	struct regmap *scpsys;
	struct regmap *infracfg;

	struct clk_bulk_data *ccif_clks;
	int num_ccif_clks;

	struct regulator *vmodem;
	struct regulator *vsram;

	u32 srclken_o1;
	u32 power_flow_config;
	u32 ccif_sram_size;
	u32 ccif_hw_reset_ver;

	int wdt_irq;
	int ccif_irq0;
	int ccif_irq1;
	bool irq_wake_enabled;

	phys_addr_t nc_smem_phys;
	size_t nc_smem_size;
	void __iomem *nc_smem_virt;

	phys_addr_t c_smem_phys;
	size_t c_smem_size;

	phys_addr_t tag_mem_phys;
	size_t tag_mem_size;

	phys_addr_t md_img_phys;
	u32 md_img_size;
	bool lk_verified;
	u32 lk_tag_count;
	struct mtk_ccci_smem_layout smem;
	u32 sim_eint_debounce_ms;

	struct mtk_ccci_ringbuf rb_normal[MTK_CCIF_QUEUE_NUM];
	struct mtk_ccci_ringbuf rb_exp[MTK_CCIF_QUEUE_NUM];

	spinlock_t ccif_lock; /* serializes CCIF0 doorbell register access */
	spinlock_t tx_lock; /* serializes TX ringbuf writes and seq counters */
	u16 tx_seq[MTK_CCCI_MAX_CH];
	unsigned long pending_ch;
	unsigned long pending_exp;

	struct workqueue_struct *rx_wq;
	struct work_struct boot_work;
	struct work_struct rx_work;
	struct work_struct exp_work;
	struct ratelimit_state unhandled_rs;
	u8 *rx_buf;

	struct completion hs1_comp;
	struct completion hs2_comp;

	struct miscdevice fs_miscdev;
	spinlock_t fs_rx_lock; /* protects fs_rx_list and fs_rx_qlen */
	struct list_head fs_rx_list;
	u32 fs_rx_qlen;
	wait_queue_head_t fs_rx_wq;
	atomic_t fs_open;
	bool fs_closing;
	atomic_t fs_rx_count;
	atomic_t fs_tx_count;

	struct miscdevice rpc_miscdev;
	spinlock_t rpc_rx_lock; /* protects rpc_rx_list and rpc_rx_qlen */
	struct list_head rpc_rx_list;
	u32 rpc_rx_qlen;
	wait_queue_head_t rpc_rx_wq;
	atomic_t rpc_open;
	bool rpc_closing;

	struct miscdevice aud_miscdev;
	spinlock_t aud_rx_lock; /* protects aud_rx_list and aud_rx_qlen */
	struct list_head aud_rx_list;
	u32 aud_rx_qlen;
	wait_queue_head_t aud_rx_wq;
	atomic_t aud_open;
	bool aud_closing;
	atomic_t aud_rx_count;
	atomic_t aud_tx_count;

	struct mtk_ccci_aux_dev *wwan_aux;
	struct mutex wwan_lock; /* serializes WWAN auxiliary lifecycle callbacks */
	const struct mtk_ccci_wwan_ops __rcu *wwan_ops;

	struct wwan_port *at_port;
	struct mtk_ccci_cmux *cmux;
	spinlock_t at_lock; /* protects at_port, at_open, and cmux */
	bool at_open;
	struct ratelimit_state at_urc_rs;
	atomic_t at_rx_count;
	atomic_t at_tx_count;

	struct mtk_ccci_dpmaif *dpmaif;
	atomic_t dpmaif_rx_pkts;
	atomic_t dpmaif_tx_pkts;
	atomic_t dpmaif_rx_irqs;

	enum mtk_ccci_state state;
	atomic_t boot_triggered;
	atomic_t hs1_done;
	atomic_t hs2_done;
	/* Stock ccci_fsm ctl->fs_ongoing: ccci_fsd holds /dev/ccci_fs */
	atomic_t fs_ongoing;
	atomic_t wdt_count;
	atomic_t rx_packets;
	atomic_t rpc_count;
	bool md_running;
};

int mtk_ccci_rb_create(struct mtk_ccci_ringbuf *rb, void __iomem *base,
		       u32 rx_size, u32 tx_size);
int mtk_ccci_rb_readable(struct mtk_ccci_ringbuf *rb);
int mtk_ccci_rb_read(struct mtk_ccci_ringbuf *rb, void *dst, u32 max_len);
int mtk_ccci_rb_write(struct mtk_ccci_ringbuf *rb, const void *src, u32 len);

int mtk_ccci_tx_send(struct mtk_ccci_dev *ccci, u32 q, void *buf, u32 len);
void mtk_ccci_register_wwan_ops(struct mtk_ccci_dev *ccci,
				const struct mtk_ccci_wwan_ops *ops);
void mtk_ccci_unregister_wwan_ops(struct mtk_ccci_dev *ccci);
void mtk_ccci_rpc_handle(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len);
int mtk_ccci_rpc_register(struct mtk_ccci_dev *ccci);
void mtk_ccci_rpc_unregister(struct mtk_ccci_dev *ccci);

int mtk_ccci_fs_register(struct mtk_ccci_dev *ccci);
void mtk_ccci_fs_unregister(struct mtk_ccci_dev *ccci);
void mtk_ccci_fs_rx(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len);

int mtk_ccci_aud_register(struct mtk_ccci_dev *ccci);
void mtk_ccci_aud_unregister(struct mtk_ccci_dev *ccci);
void mtk_ccci_aud_rx(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len);

#if IS_REACHABLE(CONFIG_MTK_CCCI_SOC)
enum mtk_ccci_state mtk_ccci_get_md_state(void);
int mtk_ccci_register_state_notifier(struct notifier_block *nb);
int mtk_ccci_unregister_state_notifier(struct notifier_block *nb);
int mtk_ccci_get_consys_smem(phys_addr_t *phys, size_t *size);
#else
static inline enum mtk_ccci_state mtk_ccci_get_md_state(void)
{
	return MTK_CCCI_STATE_INIT;
}

static inline int mtk_ccci_register_state_notifier(struct notifier_block *nb)
{
	return -ENODEV;
}

static inline int mtk_ccci_unregister_state_notifier(struct notifier_block *nb)
{
	return -ENODEV;
}

static inline int mtk_ccci_get_consys_smem(phys_addr_t *phys, size_t *size)
{
	return -ENODEV;
}
#endif

#endif /* __MTK_CCCI_H__ */
