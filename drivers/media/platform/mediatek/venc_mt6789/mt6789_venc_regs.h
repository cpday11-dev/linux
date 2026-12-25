/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 VENC MMIO register definitions.
 */

#ifndef _MT6789_VENC_REGS_H_
#define _MT6789_VENC_REGS_H_

#include <linux/bits.h>

/* Core configuration & control registers */
#define VENC_HW_MODE_SEL		0x0000
#define VENC_ENC_CFG0			0x0004
#define VENC_ENC_CFG1			0x0008
#define VENC_ENC_CFG2			0x000c
#define VENC_PIC_CTRL			0x0010
#define VENC_ENC_IDX			0x0014
#define VENC_FRM_IDX			0x0018
#define VENC_LAST_IDR_IDX		0x001c
#define VENC_RC_CFG3			0x0020
#define VENC_PIC_MB_SIZE		0x0024
#define VENC_SRC_CFG			0x0028
#define VENC_PIC_MB_NUM			0x002c
#define VENC_PROFILE_LEVEL		0x0030
#define VENC_HEVC_SLICE_CTRL		0x0038
#define VENC_HEVC_SAO_STAT		0x003c

#define VENC_RC_BITRATE			0x0048
#define VENC_RC_FPS_MODE		0x004c
#define VENC_RC_QP_LIMIT		0x0050
#define VENC_RC_MISC			0x0054

#define VENC_TRIGGER			0x0058
#define VENC_IRQ_STATUS			0x005c
#define VENC_IRQ_ACK			0x0060

/* Trigger & IRQ status bits */
#define VENC_TRIG_SPS			BIT(0)
#define VENC_TRIG_PPS			BIT(1)
#define VENC_TRIG_FRAME			BIT(2)
#define VENC_TRIG_VPS			BIT(5)

#define VENC_IRQ_SPS_DONE		BIT(0)
#define VENC_IRQ_PPS_DONE		BIT(1)
#define VENC_IRQ_FRAME_DONE		BIT(2)
#define VENC_IRQ_BS_FULL		BIT(3)
#define VENC_IRQ_VPS_DONE		BIT(7)

#define VENC_IRQ_EN_H264		0x0000003f
#define VENC_IRQ_EN_HEVC		0x000000bf

/* DMA address registers (all store dma_addr >> 4; BS_SIZE stores bytes >> 7) */
#define VENC_BS_ADDR			0x0064
#define VENC_BS_SIZE			0x0068
#define VENC_SRC_Y_ADDR			0x006c
#define VENC_SRC_U_ADDR			0x0070
#define VENC_REC_LUMA_ADDR		0x0074
#define VENC_REC_CHROMA_ADDR		0x0078
#define VENC_REF_LUMA_ADDR		0x007c
#define VENC_REF_CHROMA_ADDR		0x0080
#define VENC_MV1_ADDR			0x0084
#define VENC_MV2_ADDR			0x0088
#define VENC_RCPU_CODE_ADDR		0x008c
#define VENC_RCPU_INFO_ADDR		0x0090
#define VENC_SRC_V_ADDR			0x0094
#define VENC_BS_BYTE_CNT		0x0098

#define VENC_IRQ_ENABLE			0x00a4
#define VENC_SW_RESET			0x00a8

#define VENC_RC_EXT			0x00e4
#define VENC_CLOCK_GATE			0x00ec

#define VENC_H264_LTR_CTRL0		0x0124
#define VENC_H264_LTR_CTRL1		0x0128
#define VENC_MISC_CFG			0x012c
#define VENC_H264_GCE_IRQ_CFG		0x0130
#define VENC_CORE_NUM_CFG		0x013c
#define VENC_RGB_CSC_CFG		0x0144
#define VENC_H264_SLICE_EXT		0x016c

#define VENC_HEVC_RDO_CFG0		0x0180
#define VENC_HEVC_RDO_CFG1		0x0184
#define VENC_HEVC_FPS_NUM		0x0190
#define VENC_HEVC_FPS_DEN		0x0194
#define VENC_SMI_ULTRA_CTRL		0x01c0
#define VENC_SMI_ULTRA_TH		0x01c4
#define VENC_DBG_MB_CNT			0x01cc
#define VENC_DBG_MB_XY			0x01d0
#define VENC_RGB_FMT_CFG		0x01ec
#define VENC_RGB_STRIDE			0x01f0

#define VENC_GCE_CTRL			0x1030
#define VENC_HEVC_PIC_SIZE		0x114c
#define VENC_HEVC_PIC_CROP		0x1150
#define VENC_HEVC_PITCH			0x1154
#define VENC_HEVC_MB_DIM		0x115c
#define VENC_FRRC_INFO_ADDR		0x1170
#define VENC_SMI_PERF1			0x11a0
#define VENC_MULTI_CORE_ID		0x11c0
#define VENC_HEVC_POC_DELTA		0x11c4
#define VENC_AXI_BURST_CFG		0x11c8
#define VENC_HEVC_REF_CFG		0x11cc
#define VENC_H264_WP_CFG		0x11d0
#define VENC_H264_EXT_CFG		0x1204
#define VENC_HEVC_CQ_MODE		0x1240
#define VENC_H264_EXT_CFG2		0x1268
#define VENC_SMI_PERF2			0x129c
#define VENC_HEVC_ME_CFG		0x12b0

/* Source scan_type values for VENC_SRC_CFG[31:29] */
#define VENC_SCAN_NV12			0
#define VENC_SCAN_I420			3
#define VENC_SCAN_NV21			4

#endif /* _MT6789_VENC_REGS_H_ */
