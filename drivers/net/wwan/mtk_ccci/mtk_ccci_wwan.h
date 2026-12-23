/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 CCCI WWAN control port and DPMAIF data-plane internals.
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#ifndef __MTK_CCCI_WWAN_H__
#define __MTK_CCCI_WWAN_H__

#include <linux/soc/mediatek/mtk_ccci.h>

int mtk_ccci_at_register(struct mtk_ccci_dev *ccci);
void mtk_ccci_at_unregister(struct mtk_ccci_dev *ccci);
void mtk_ccci_at_rx(struct mtk_ccci_dev *ccci, const u8 *pkt, u32 len);

int mtk_ccci_dpmaif_init(struct mtk_ccci_dev *ccci);
void mtk_ccci_dpmaif_uninit(struct mtk_ccci_dev *ccci);
int mtk_ccci_dpmaif_start(struct mtk_ccci_dev *ccci);
int mtk_ccci_dpmaif_register_wwan(struct mtk_ccci_dev *ccci);
int mtk_ccci_dpmaif_get_default_if_id(struct mtk_ccci_dev *ccci);
int mtk_ccci_dpmaif_set_default_if_id(struct mtk_ccci_dev *ccci, u32 new_id);
void mtk_ccci_dpmaif_smem_tx_irq(struct mtk_ccci_dev *ccci);
void mtk_ccci_dpmaif_set_irq_wake(struct mtk_ccci_dev *ccci, bool on);
void mtk_ccci_dpmaif_suspend(struct mtk_ccci_dev *ccci);
void mtk_ccci_dpmaif_resume(struct mtk_ccci_dev *ccci);

#endif /* __MTK_CCCI_WWAN_H__ */
