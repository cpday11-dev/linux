/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 CONNSYS (SOC2_2 + MT6631/MT6635) Core Driver Public API
 *
 * Provides clean in-tree kernel interfaces for CONNSYS power/reset control,
 * STP transport channels (Bluetooth HCI, GPS L1/L5, WMT), A-die identification,
 * and shared EMI access without Android userspace daemons.
 */

#ifndef __LINUX_SOC_MEDIATEK_MTK_CONNSYS_H__
#define __LINUX_SOC_MEDIATEK_MTK_CONNSYS_H__

#include <linux/auxiliary_bus.h>
#include <linux/notifier.h>
#include <linux/types.h>

#define MTK_CONNSYS_ADIE_MT6631		0x6631
#define MTK_CONNSYS_ADIE_MT6635		0x6635

#define MTK_CONNSYS_BT_AUX_ID		"mtk_connsys.bt"

enum mtk_connsys_func {
	MTK_CONNSYS_FUNC_BT	= 0,
	MTK_CONNSYS_FUNC_FM	= 1,
	MTK_CONNSYS_FUNC_GPS	= 2,
	MTK_CONNSYS_FUNC_WIFI	= 3,
	MTK_CONNSYS_FUNC_GPSL5	= 4,
	MTK_CONNSYS_FUNC_MAX
};

enum mtk_connsys_stp_ch {
	MTK_STP_CH_BT		= 0,
	MTK_STP_CH_FM		= 1,
	MTK_STP_CH_GPS		= 2,
	MTK_STP_CH_WIFI		= 3,
	MTK_STP_CH_WMT		= 4,
	MTK_STP_CH_STP		= 5,
	MTK_STP_CH_INFO		= 6,
	MTK_STP_CH_GPSL5	= MTK_STP_CH_INFO,
	MTK_STP_CH_ANT		= 7,
	MTK_STP_CH_MAX
};

enum mtk_connsys_reset_event {
	MTK_CONNSYS_RESET_START		= 0,
	MTK_CONNSYS_RESET_END		= 1,
	MTK_CONNSYS_RESET_FAILED	= 2,
};

struct device;
struct mtk_connsys_dev;

struct mtk_connsys_aux_dev {
	struct auxiliary_device adev;
	struct mtk_connsys_dev *connsys;
};

typedef void (*mtk_stp_rx_cb_t)(void *ctx, const u8 *buf, size_t len);

struct mtk_connsys_dev *mtk_connsys_get(struct device *consumer);
void mtk_connsys_put(struct mtk_connsys_dev *connsys);

bool mtk_connsys_is_ready(struct mtk_connsys_dev *connsys);
int mtk_connsys_wait_ready(struct mtk_connsys_dev *connsys,
			   unsigned long timeout_ms);

int mtk_connsys_func_on(struct mtk_connsys_dev *connsys,
			enum mtk_connsys_func func);
int mtk_connsys_func_off(struct mtk_connsys_dev *connsys,
			 enum mtk_connsys_func func);
int mtk_connsys_gps_suspend_ctrl(struct mtk_connsys_dev *connsys,
				 enum mtk_connsys_func func, bool suspend);
int mtk_connsys_gps_mcu_ctrl(struct mtk_connsys_dev *connsys,
			     const u8 *tx_buf, size_t tx_len,
			     u8 *rx_buf, size_t rx_max, size_t *rx_len);

int mtk_connsys_stp_send(struct mtk_connsys_dev *connsys,
			 enum mtk_connsys_stp_ch ch,
			 const u8 *buf, size_t len);
int mtk_connsys_stp_register_rx(struct mtk_connsys_dev *connsys,
				enum mtk_connsys_stp_ch ch,
				mtk_stp_rx_cb_t cb, void *ctx);
void mtk_connsys_stp_unregister_rx(struct mtk_connsys_dev *connsys,
				   enum mtk_connsys_stp_ch ch);

int mtk_connsys_register_reset_notifier(struct mtk_connsys_dev *connsys,
					struct notifier_block *nb);
int mtk_connsys_unregister_reset_notifier(struct mtk_connsys_dev *connsys,
					  struct notifier_block *nb);
int mtk_connsys_trigger_reset(struct mtk_connsys_dev *connsys);

u32 mtk_connsys_get_chip_id(struct mtk_connsys_dev *connsys);
u32 mtk_connsys_get_hw_ver(struct mtk_connsys_dev *connsys);
u32 mtk_connsys_get_fw_ver(struct mtk_connsys_dev *connsys);
u32 mtk_connsys_get_adie_id(struct mtk_connsys_dev *connsys);
u8 mtk_connsys_get_co_clock_flag(struct mtk_connsys_dev *connsys);
u32 mtk_connsys_get_gps_lna_pin(struct mtk_connsys_dev *connsys);
bool mtk_connsys_is_resetting(struct mtk_connsys_dev *connsys);
char mtk_connsys_get_fw_flavor(struct mtk_connsys_dev *connsys);
phys_addr_t mtk_connsys_get_emi_phys(struct mtk_connsys_dev *connsys,
				     size_t *size);
int mtk_connsys_emi_read(struct mtk_connsys_dev *connsys, u32 offset,
			 void *buf, size_t len);
int mtk_connsys_emi_write(struct mtk_connsys_dev *connsys, u32 offset,
			  const void *buf, size_t len);
int mtk_connsys_emi_write_u32(struct mtk_connsys_dev *connsys, u32 offset,
			      u32 val);

#endif /* __LINUX_SOC_MEDIATEK_MTK_CONNSYS_H__ */
