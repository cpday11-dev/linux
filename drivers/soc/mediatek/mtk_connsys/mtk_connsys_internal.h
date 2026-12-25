/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Internal definitions for MediaTek MT6789 CONNSYS core driver.
 */

#ifndef __MTK_CONNSYS_INTERNAL_H__
#define __MTK_CONNSYS_INTERNAL_H__

#include <linux/atomic.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include <linux/soc/mediatek/mtk_connsys.h>

/* =========================================================================
 * DT reg index layout for mediatek,mt6789-consys (consys@18002000)
 * ========================================================================= */
enum mtk_consys_reg_idx {
	CONSYS_REG_MCU		= 0,	/* 0x18002000 CONN_MCU_CONFIG */
	CONSYS_REG_TOPRGU	= 1,	/* 0x10007000 TOPRGU / AP_RGU */
	CONSYS_REG_INFRACFG_AO	= 2,	/* 0x10001000 INFRACFG_AO */
	CONSYS_REG_SPM		= 3,	/* 0x10006000 SPM / SCPSYS */
	CONSYS_REG_HIF_ON	= 4,	/* 0x18007000 CONN_HIF_ON (HOST_CSR) */
	CONSYS_REG_TOP_MISC_OFF	= 5,	/* 0x180B1000 CONN_TOP_MISC_OFF */
	CONSYS_REG_MCU_CFG_ON	= 6,	/* 0x180A3000 MCU_CFG_ON */
	CONSYS_REG_MCU_CIRQ	= 7,	/* 0x180A5000 MCU_CIRQ */
	CONSYS_REG_TOP_MISC_ON	= 8,	/* 0x180C1000 CONN_TOP_MISC_ON */
	CONSYS_REG_HIF_PDMA	= 9,	/* 0x18004000 CONN_HIF_PDMA */
	CONSYS_REG_AP_PCCIF4	= 10,	/* 0x1024C000 AP_PCCIF4 */
	CONSYS_REG_PERICFG	= 11,	/* 0x10003000 PERICFG */
	CONSYS_REG_MAX
};

/* Auxiliary physical bases outside consys DT reg list */
#define MT6789_GPIO_BASE		0x10005000
#define MT6789_GPIO_SIZE		0x00001000
#define MT6789_IOCFG_RT_BASE		0x11EA0000
#define MT6789_IOCFG_RT_SIZE		0x00000100
#define MT6789_CONN_RGU_ON_BASE		0x180C0000
#define MT6789_CONN_RGU_ON_SIZE		0x00000400
#define MT6789_CONN_RF_SPI_BASE		0x180C6000
#define MT6789_CONN_RF_SPI_SIZE		0x00000100
#define MT6789_CONN_MCU_BTIF0_BASE	0x180A2000
#define MT6789_CONN_MCU_BTIF0_SIZE	0x00000100
#define MT6789_PERICFG_PHYS		0x10003000

/* CONN_MCU_CONFIG (0x18002000) */
#define MCU_HW_VER			0x000
#define MCU_FW_VER			0x004
#define MCU_CONN2AP_SW_IRQ_CLR		0x14C
#define MCU_CONN2AP_SW_IRQ_STA		0x150
#define MCU_SW_DBG_CTL			0x16C
#define MCU_BUSHANGCR			0x440
#define MCU_BT_EMI_ENTRY_ADDR		0x504
#define MCU_WF_EMI_ENTRY_ADDR		0x508
#define MCU_COM_REG0			0x600
#define MCU_COM_REG0_IDLE_MAGIC		0x00001D1E

/* TOPRGU (0x10007000) */
#define TOPRGU_WDT_SWSYSRST		0x018
#define TOPRGU_SWSYSRST_KEY		0x88000000
#define TOPRGU_SWSYSRST_CONN_BIT	BIT(12)
#define TOPRGU_SWSYSRST_MASK		(0xFF000000 | TOPRGU_SWSYSRST_CONN_BIT)

/* INFRACFG_AO (0x10001000) */
#define INFRA_EMI_MAPPING		0x380
#define INFRA_EMI_PERI_MAPPING		0x388
#define INFRA_EMI_AP_MD_MAPPING		0x39C
#define INFRA_EMI_REMAP_MASK		0x000FFFFF
#define INFRA_CON_STA_REG		0xC14
#define INFRA_CON_PWR_ON_BIT		BIT(0)
#define INFRA_CON_SW_READY_BIT		BIT(1)
#define INFRA_AP2CONN_OSC_EN		0xF00
#define INFRA_AP2CONN_WAKEUP_BIT	BIT(9)

/* SPM (0x10006000) */
#define SPM_POWERON_CONFIG_EN		0x000
#define SPM_POWERON_CONFIG_KEY		0x0B160001
#define SPM_POWERON_CONFIG_MASK		0xFFFF0001

/* CONN_HIF_ON (0x18007000) */
#define HIF_ON_CLOCK_CHECK		0x000
#define HIF_ON_CLOCK_CHECK_VAL		0x00030000
#define HIF_ON_HCLK_BIT			BIT(16)
#define HIF_ON_OSCCLK_BIT		BIT(17)
#define HIF_ON_CFG_RSV			0x01C
#define HIF_ON_CFG_RSV_CPU_RST_B	BIT(7)
#define HIF_ON_SLEEP_CNT_CTRL		0x058
#define HIF_ON_SLEEP_INFO_CTRL		0x05C
#define HIF_ON_SLEEP_TIMER		0x060
#define HIF_ON_SLEEP_COUNTER		0x064
#define HIF_ON_CPUPCR			0x104
#define HIF_ON_MAILBOX_DBG		0x120

/* CONN_TOP_MISC_OFF (0x180B1000) */
#define TOP_MISC_OFF_CONNSYS_VER	0x010
#define TOP_MISC_OFF_CONNSYS_CFG	0x01C
#define MT6789_CONN_HW_VER		0x100C0000

/* CONN_TOP_MISC_ON (0x180C1000) */
#define TOP_MISC_ON_RSV			0x130
#define TOP_MISC_ON_RSV_ADIE_6631	BIT(8)
#define TOP_MISC_ON_EMI_SLPPROT_EN	0x168
#define TOP_MISC_ON_OSC_CTL		0x200
#define TOP_MISC_ON_OSC_CTL_2		0x204
#define TOP_MISC_ON_RC_OSC_CTL_0	0x240
#define TOP_MISC_ON_MON_CTL		0x310
#define TOP_MISC_ON_MON_FLAG_SEL0	0x320
#define TOP_MISC_ON_MON_FLAG_SEL1	0x328
#define TOP_MISC_ON_MON_FLAG_SEL2	0x32C
#define TOP_MISC_ON_MON_FLAG_SEL3	0x330
#define TOP_MISC_ON_MON_FLAG_SEL4	0x334
#define TOP_MISC_ON_MON_OUT		0x340
#define TOP_MISC_ON_ADIE_CTL		0x500

/* CONN_HIF_PDMA (0x18004000) */
#define HIF_PDMA_AXI_RREADY		0x154
#define HIF_PDMA_AXI_RREADY_FORCE_HIGH	BIT(1)

/* AP_PCCIF4 (0x1024C000) */
#define AP_PCCIF4_ACK			0x014

/* CONN_RGU_ON (0x180C0000) */
#define CONN_RGU_ON_MCUSYS_DLY_CTL	0x284

/* CONN_RF_SPI (0x180C6000) */
#define RF_SPI_STA			0x000
#define RF_SPI_TOP_ADDR			0x050
#define RF_SPI_TOP_WDAT			0x054
#define RF_SPI_TOP_RDAT			0x058
#define RF_SPI_ADIE_6631_ADDR		0x0000B024
#define RF_SPI_ADIE_6635_ADDR		0x0000B02C

/* CONN_MCU_BTIF0 (0x180A2000) */
#define CONN_MCU_BTIF_WAK		0x064

/* GPIO (0x10005000) & IOCFG_RT (0x11EA0000) */
#define GPIO_DIR2			0x020
#define GPIO_DIR5_SET			0x054
#define GPIO_DOUT2			0x120
#define GPIO_DOUT5_SET			0x154
#define GPIO_MODE8			0x380
#define GPIO_MODE22			0x460
#define GPIO_MODE23			0x470
#define IOCFG_RT_DRV_CFG1		0x010

/* MT6358/MT6366 PMIC Regmap Addresses */
#define PMIC_VCN18_EN_ADDR		0x1C58
#define PMIC_VCN18_OP_EN_ADDR		0x1C5A
#define PMIC_VCN18_HW0_OP_CFG_ADDR	0x1C60
#define PMIC_VCN33_EN_0_ADDR		0x1D1C
#define PMIC_VCN33_OP_EN_ADDR		0x1D1E
#define PMIC_VCN33_HW0_OP_CFG_ADDR	0x1D24
#define PMIC_VCN28_OP_EN_ADDR		0x1D8A
#define PMIC_VCN28_OP_EN_SET_ADDR	0x1D8C
#define PMIC_VCN28_OP_EN_CLR_ADDR	0x1D8E
#define PMIC_VCN28_HW0_OP_CFG_ADDR	0x1D90
#define PMIC_VS2_VOSEL_SLEEP_ADDR	0x170A
#define PMIC_VS2_VOTER_EN_SET_ADDR	0x1726
#define PMIC_VS2_VOTER_EN_CLR_ADDR	0x1728
#define PMIC_VS2_VOTER_VOSEL_ADDR	0x172A
#define PMIC_VS2_VOSEL_ADDR		0x172E

/* CONNSYS EMI Layout (5 MiB dynamic LK Region 27, FW base 0xF0000000) */
#define CONSYS_EMI_FW_BASE		0xF0000000U
#define CONSYS_EMI_MCU_PATCH_OFF	0x000000U
#define CONSYS_EMI_MET_OFF		0x050000U
#define CONSYS_EMI_LOG_OFF		0x058000U
#define CONSYS_EMI_LOG_SIZE		0x030000U
#define CONSYS_EMI_COREDUMP_OFF		0x088000U
#define CONSYS_EMI_COREDUMP_SIZE	0x0C8000U
#define CONSYS_EMI_BT_PATCH_OFF		0x170000U
#define CONSYS_EMI_WIFI_PATCH_OFF	0x2A0000U

/* Dedicated FW Log EMI Header (relative to CONSYS_EMI_LOG_OFF) */
#define CONNLOG_AP_STATE_OFF		0x20
#define CONNLOG_IRQ_CNT_OFF		0x30
#define CONNLOG_READY_PAT_OFF		0x38

/* Coredump / Sync Sub-Offsets (relative to CONSYS_EMI_COREDUMP_OFF) */
#define CONSYS_EMI_OUTBAND_ASSERT_OFF	0x030
#define CONSYS_EMI_OUTBAND_ASSERT_MAGIC	0x19B30BB1U
#define CONSYS_EMI_BT_BUILDTIME_OFF	0x300
#define CONSYS_EMI_WIFI_BUILDTIME_OFF	0x310
#define CONSYS_EMI_MCU_BUILDTIME_OFF	0x320

/* 48-byte (0x30) header stripped from soc2_2_ram_*_hdr.bin before EMI copy */
struct mtk_connsys_rom_patch_hdr {
	u8 date_time[16];
	u8 plat[4];
	__be16 hw_ver;
	__be16 sw_ver;
	__be32 patch_addr;
	__be32 patch_type;
	u32 crc[4];
} __packed;

static_assert(sizeof(struct mtk_connsys_rom_patch_hdr) == 48);

/* =========================================================================
 * STP Protocol Definitions
 * ========================================================================= */
#define MTK_STP_WINSIZE			7
#define MTK_STP_MAX_PKT_LEN		2048
#define MTK_STP_TX_TIMEOUT_MS		180
#define MTK_STP_RETRY_LIMIT		10
#define MTK_STP_PSM_IDLE_MS		30

enum mtk_stp_mode {
	MTK_STP_MODE_DISABLED	= 0,
	MTK_STP_MODE_MANDATORY	= 1,
	MTK_STP_MODE_FULL	= 2,
};

enum mtk_stp_parse_state {
	STP_PARSE_SYNC		= 0,
	STP_PARSE_SEQ		= 1,
	STP_PARSE_ACK		= 2,
	STP_PARSE_LEN		= 3,
	STP_PARSE_CSUM		= 4,
	STP_PARSE_DATA		= 5,
	STP_PARSE_CRC1		= 6,
	STP_PARSE_CRC2		= 7,
	STP_PARSE_RESYNC1	= 8,
	STP_PARSE_RESYNC2	= 9,
	STP_PARSE_RESYNC3	= 10,
	STP_PARSE_RESYNC4	= 11,
};

enum mtk_psm_state {
	MTK_PSM_ACT		= 0,
	MTK_PSM_ACT_INACT	= 1,
	MTK_PSM_INACT		= 2,
	MTK_PSM_INACT_ACT	= 3,
};

/* =========================================================================
 * WMT Wire Definitions
 * ========================================================================= */
#define WMT_PKT_TYPE_CMD		0x01
#define WMT_PKT_TYPE_EVT		0x02

#define WMT_OP_PATCH			0x01
#define WMT_OP_TEST			0x02
#define WMT_OP_WAKEUP			0x03
#define WMT_OP_HIF			0x04
#define WMT_OP_STRAP_CONF		0x05
#define WMT_OP_FUNC_CTRL		0x06
#define WMT_OP_RESET			0x07
#define WMT_OP_REG_RW			0x08
#define WMT_OP_COEX			0x10
#define WMT_OP_THERM			0x11
#define WMT_OP_RF_CAL			0x14
#define WMT_OP_GPS_MCU_CTRL		0x32
#define WMT_OP_DEDICATED_LOG		0xF0

#define WMT_FUNC_ID_GPS			0x02
#define WMT_FUNC_ID_GPSL5		0x06

#define MT6789_SOC_CHIP_ID		0x6789

#define WMT_CMD_TIMEOUT_MS		2500

/* Parsed WMT_SOC.cfg parameters (CPDAY11 defaults if file absent) */
struct mtk_wmt_cfg {
	u8 co_clock_flag;
	u8 bt_tssi_from_wifi;
	u16 bt_tssi_target;
	u8 wifi_ant_swap_mode;
	u8 wifi_main_ant_polarity;
	u8 wifi_ant_swap_ant_sel_gpio;
	u8 coex_bt_ctrl[3];
	u8 coex_opp_ratio[3];
	u8 coex_ble_ratio[3];
	u32 vcn33_uv;
	u32 gps_lna_pin;
	bool disable_deep_sleep;
};

/* =========================================================================
 * BTIF Sub-Driver Internal Interface
 * ========================================================================= */
struct mtk_btif_dev;
typedef void (*mtk_btif_rx_cb_t)(void *ctx, const u8 *buf, size_t len);

struct mtk_btif_dev *mtk_btif_get(void);
void mtk_btif_put(struct mtk_btif_dev *btif);
int mtk_btif_open(struct mtk_btif_dev *btif, mtk_btif_rx_cb_t rx_cb, void *ctx);
void mtk_btif_close(struct mtk_btif_dev *btif);
int mtk_btif_write(struct mtk_btif_dev *btif, const u8 *buf, size_t len);
int mtk_btif_enter_dpidle(struct mtk_btif_dev *btif);
int mtk_btif_exit_dpidle(struct mtk_btif_dev *btif);
int mtk_btif_wakeup_consys(struct mtk_btif_dev *btif);

/* =========================================================================
 * Main CONNSYS Device State
 * ========================================================================= */
struct mtk_stp_tx_slot {
	u8 frame[MTK_STP_MAX_PKT_LEN + 6];
	size_t len;
	u8 type;
};

struct mtk_stp_state {
	spinlock_t lock;
	enum mtk_stp_mode mode;
	bool ready;

	/* TX sliding window */
	u8 txseq;
	u8 txack;
	u8 rxack;
	u8 winspace;
	u8 expected_rxseq;
	u8 retry_count;
	struct mtk_stp_tx_slot tx_slots[8];
	struct timer_list tx_timer;
	struct work_struct retry_work;
	struct work_struct assert_work;

	/* RX byte-stream parser */
	enum mtk_stp_parse_state parse_state;
	u8 hdr[4];
	u8 pkt_seq;
	u8 pkt_ack;
	u8 pkt_type;
	u16 pkt_len;
	u16 rx_pos;
	u16 rx_crc;
	u8 rx_buf[MTK_STP_MAX_PKT_LEN];
	u8 deliver_buf[MTK_STP_MAX_PKT_LEN];

	/* Channel RX callbacks */
	spinlock_t cb_lock;
	mtk_stp_rx_cb_t rx_cb[MTK_STP_CH_MAX];
	void *rx_ctx[MTK_STP_CH_MAX];

	/* PSM sleep/wakeup state */
	bool psm_enabled;
	enum mtk_psm_state psm_state;
	struct mutex psm_lock;
	struct delayed_work psm_sleep_work;
	struct work_struct psm_eirq_work;
	struct completion psm_wake_comp;
	bool bgf_irq_enabled;
};

struct mtk_connsys_dev {
	struct device *dev;
	struct platform_device *pdev;
	struct mtk_btif_dev *btif;

	void __iomem *regs[CONSYS_REG_MAX];
	void __iomem *gpio_base;
	void __iomem *iocfg_rt_base;
	void __iomem *conn_rgu_on_base;
	void __iomem *conn_btif0_base;

	int bgf_irq;
	int log_irq;

	struct clk *ccif_clk;
	struct regmap *pmic_regmap;
	struct regulator *vcn18;
	struct regulator *vcn28;
	struct regulator *vcn33_bt;
	struct regulator *vcn33_wifi;

	/* MT6635 VS2 backup */
	bool vs2_saved;
	unsigned int vs2_vosel_orig;
	unsigned int vs2_vosel_sleep_orig;
	unsigned int vs2_voter_vosel_orig;

	/* EMI (5 MiB LK Region 27) */
	phys_addr_t emi_phys;
	size_t emi_size;
	void __iomem *emi_virt;
	void __iomem *emi_log_virt;
	void __iomem *emi_coredump_virt;

	/* Hardware / power state */
	struct mutex state_lock;
	spinlock_t pwr_off_lock;
	atomic_t powered;
	bool sw_ready;
	bool resetting;
	u32 adie_id;
	u32 hw_ver;
	u32 fw_ver;
	unsigned long active_funcs;	/* bitmask of enum mtk_connsys_func */
	unsigned long suspended_funcs;	/* HW-suspended GPS functions */
	bool vcn28_efuse_on;
	bool vcn28_gps_on;

	/* RF calibration backup for warm reset */
	u8 *bt_cal_buf;
	size_t bt_cal_len;
	u8 *wifi_cal_buf;
	u32 wifi_cal_emi_off;
	u32 wifi_cal_len;

	/* Config, STP, WMT sync */
	struct mtk_wmt_cfg cfg;
	struct mtk_stp_state stp;
	struct workqueue_struct *wq;

	struct mutex wmt_cmd_lock;
	struct completion wmt_evt_comp;
	u8 wmt_evt_buf[512];
	size_t wmt_evt_len;
	u8 wmt_wait_opcode;
	bool wmt_waiting;

	/* Modem MCIF interlock & async boot */
	bool modem_present;
	struct notifier_block md_nb;
	struct delayed_work init_work;
	struct work_struct reset_work;
	struct completion ready_comp;
	int init_err;

	/* PM / Thermal / Reset notifiers / Auxiliary children */
	struct notifier_block pm_nb;
	struct thermal_zone_device *tz;
	struct blocking_notifier_head reset_notifiers;
	struct mtk_connsys_aux_dev *bt_aux;
};

/* Internal helpers across compilation units */
extern struct platform_driver mtk_btif_driver;
extern bool mtk_connsys_enable_psm;

int mtk_connsys_hw_init_resources(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_deinit_resources(struct mtk_connsys_dev *connsys);
int mtk_connsys_hw_detect_adie(struct mtk_connsys_dev *connsys);
int mtk_connsys_hw_power_on(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_power_off(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_force_pdma_rready(struct mtk_connsys_dev *connsys, bool en);
void mtk_connsys_hw_vcn28_ctrl(struct mtk_connsys_dev *connsys, bool on);
void mtk_connsys_hw_paldo_ctrl(struct mtk_connsys_dev *connsys,
			       enum mtk_connsys_func func, bool on);
void mtk_connsys_hw_set_md_consys_emi(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_clear_con_sta(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_ack_bgf_irq(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_bgf_irq_ctrl(struct mtk_connsys_dev *connsys, bool en);
void mtk_connsys_hw_sleep_info_enable(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_sleep_info_clear(struct mtk_connsys_dev *connsys);
int mtk_connsys_hw_sleep_info_read(struct mtk_connsys_dev *connsys, u32 type,
				   u64 *cnt, u64 *timer);
void mtk_connsys_hw_set_log_ap_state(struct mtk_connsys_dev *connsys, u32 st);
bool mtk_connsys_hw_check_reg_readable(struct mtk_connsys_dev *connsys);
void mtk_connsys_hw_force_assert_pin(struct mtk_connsys_dev *connsys);

void mtk_stp_init(struct mtk_connsys_dev *connsys);
void mtk_stp_deinit(struct mtk_connsys_dev *connsys);
void mtk_stp_reset_state(struct mtk_connsys_dev *connsys, enum mtk_stp_mode mode);
void mtk_stp_set_ready(struct mtk_connsys_dev *connsys, bool ready);
void mtk_stp_rx_bytes(void *ctx, const u8 *buf, size_t len);
int mtk_stp_send_raw(struct mtk_connsys_dev *connsys, enum mtk_connsys_stp_ch ch,
		     const u8 *buf, size_t len);
void mtk_stp_psm_enable(struct mtk_connsys_dev *connsys, bool en);
int mtk_stp_psm_wake(struct mtk_connsys_dev *connsys);
void mtk_stp_psm_notify_wakeup_evt(struct mtk_connsys_dev *connsys);
void mtk_stp_psm_bgf_irq(struct mtk_connsys_dev *connsys);

void mtk_wmt_load_cfg(struct mtk_connsys_dev *connsys);
int mtk_wmt_cmd(struct mtk_connsys_dev *connsys, u8 opcode,
		const void *param, size_t param_len,
		u8 *evt_buf, size_t evt_buf_sz, size_t *evt_len_out);
int mtk_wmt_sw_init(struct mtk_connsys_dev *connsys, bool is_warm_reset);
int mtk_wmt_utc_sync(struct mtk_connsys_dev *connsys);
int mtk_wmt_bt_func_ctrl(struct mtk_connsys_dev *connsys, bool on);
int mtk_wmt_gps_func_ctrl(struct mtk_connsys_dev *connsys,
			  enum mtk_connsys_func func, bool on);
int mtk_wmt_gps_mcu_ctrl(struct mtk_connsys_dev *connsys,
			 const u8 *tx_buf, size_t tx_len,
			 u8 *rx_buf, size_t rx_max, size_t *rx_len);
int mtk_wmt_read_temp_mc(struct mtk_connsys_dev *connsys, int *temp_mc);
void mtk_wmt_rx_handler(void *ctx, const u8 *buf, size_t len);

#endif /* __MTK_CONNSYS_INTERNAL_H__ */
