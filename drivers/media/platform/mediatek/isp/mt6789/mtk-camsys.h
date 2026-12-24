/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6789 Camera Subsystem (SENINF + MIPI_RX_ANA + CAMSV)
 */

#ifndef __MTK_MT6789_CAMSYS_H__
#define __MTK_MT6789_CAMSYS_H__

#include <linux/clk.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-v4l2.h>

#define MTK_SENINF_DRIVER_NAME		"mtk-seninf"
#define MTK_SENINF_MAX_PORTS		4

#define MTK_CAMSYS_MIN_WIDTH		64
#define MTK_CAMSYS_MIN_HEIGHT		64
#define MTK_CAMSYS_MAX_WIDTH		4608
#define MTK_CAMSYS_MAX_HEIGHT		3456
#define MTK_CAMSYS_DEF_WIDTH		1920
#define MTK_CAMSYS_DEF_HEIGHT		1080

/* SENINF_TOP registers (base 0x1a004000) */
#define SENINF_TOP_MUX_CTRL_0		0x0010
#define SENINF_TOP_MUX_CTRL_1		0x0014
#define SENINF_TOP_PHY_SENINF_CTL(p)	(0x0060 + (p) * 4)

/* SENINF_CAM_MUX registers (base + 0x0400) */
#define SENINF_CAM_MUX_BASE		0x0400
#define SENINF_CAM_MUX_CTRL(n)		(SENINF_CAM_MUX_BASE + (n) * 4)
#define SENINF_CAM_MUX_EN		(SENINF_CAM_MUX_BASE + 0x0010)
#define SENINF_CAM_MUX_OPT(m)		(SENINF_CAM_MUX_BASE + 0x0020 + (m) * 4)
#define SENINF_CAM_MUX_IRQ_STATUS	(SENINF_CAM_MUX_BASE + 0x00a0)
#define SENINF_CAM_MUX_IRQ_EN		(SENINF_CAM_MUX_BASE + 0x00a8)
#define SENINF_CAM_MUX_CHK_CTL_0(m)	(SENINF_CAM_MUX_BASE + 0x0100 + (m) * 0x10)
#define SENINF_CAM_MUX_CHK_CTL_1(m)	(SENINF_CAM_MUX_BASE + 0x0104 + (m) * 0x10)
#define SENINF_CAM_MUX_CHK_RES(m)	(SENINF_CAM_MUX_BASE + 0x0108 + (m) * 0x10)

/* Per-SENINF blocks (i = 0..7, stride 0x1000) */
#define SENINF_CTRL(i)			(0x0200 + (i) * 0x1000)
#define SENINF_CTRL_CSI2_IP_EN(i)	(0x0210 + (i) * 0x1000)
#define SENINF_CTRL_TM_IP_EN(i)		(0x0220 + (i) * 0x1000)

/* SENINF Test Model Generator (TG) */
#define SENINF_TG_TM_CTL(i)		(0x0608 + (i) * 0x1000)
#define SENINF_TG_TM_SIZE(i)		(0x060c + (i) * 0x1000)
#define SENINF_TG_TM_CLK(i)		(0x0610 + (i) * 0x1000)
#define SENINF_TG_TM_DUM(i)		(0x0618 + (i) * 0x1000)

/* SENINF CSI2 RX */
#define SENINF_CSI2_EN(i)		(0x0a00 + (i) * 0x1000)
#define SENINF_CSI2_OPT(i)		(0x0a04 + (i) * 0x1000)
#define SENINF_CSI2_HDR_MODE_0(i)	(0x0a08 + (i) * 0x1000)
#define SENINF_CSI2_RESYNC_MERGE_CTL(i)	(0x0a10 + (i) * 0x1000)
#define SENINF_CSI2_IRQ_STATUS(i)	(0x0ac8 + (i) * 0x1000)
#define SENINF_CSI2_DBG_CTRL(i)		(0x0ae0 + (i) * 0x1000)

/* SENINF MUX (m = 0..7, stride 0x1000) */
#define SENINF_MUX_CTRL_0(m)		(0x0d00 + (m) * 0x1000)
#define SENINF_MUX_CTRL_1(m)		(0x0d04 + (m) * 0x1000)
#define SENINF_MUX_OPT(m)		(0x0d08 + (m) * 0x1000)

/* MIPI_RX_ANA registers (base 0x11c80000, stride 0x4000 per CSI port 0..3) */
#define MIPI_RX_CSI_A(p)		((p) * 0x4000 + 0x0000)
#define MIPI_RX_CSI_B(p)		((p) * 0x4000 + 0x1000)
#define MIPI_RX_DPHY_TOP(p)		((p) * 0x4000 + 0x2000)
#define MIPI_RX_CPHY_TOP(p)		((p) * 0x4000 + 0x3000)

#define MIPI_ANA_00			0x0000
#define MIPI_ANA_04			0x0004
#define MIPI_ANA_08			0x0008
#define MIPI_ANA_0C			0x000c
#define MIPI_ANA_10			0x0010
#define MIPI_ANA_14			0x0014
#define MIPI_ANA_18			0x0018
#define MIPI_ANA_1C			0x001c
#define MIPI_ANA_20			0x0020
#define MIPI_ANA_24			0x0024
#define MIPI_ANA_F0			0x00f0

#define DPHY_RX_LANE_EN			0x0000
#define DPHY_RX_LANE_SELECT		0x0004
#define DPHY_RX_DATA_LANE0_HS_PARAM	0x0010
#define DPHY_RX_DATA_LANE1_HS_PARAM	0x0014
#define DPHY_RX_DATA_LANE0_HS_SETTLE	0x0020
#define DPHY_RX_DATA_LANE1_HS_SETTLE	0x0024
#define DPHY_RX_DATA_LANE2_HS_SETTLE	0x0028
#define DPHY_RX_DATA_LANE3_HS_SETTLE	0x002c

/* CAMSV registers (CAMSV2=0x1a092000, CAMSV3=0x1a093000, CAMSV4=0x1a094000) */
#define CAMSV_MODULE_EN			0x0010
#define CAMSV_MODULE_EN_TG_EN		BIT(0)
#define CAMSV_MODULE_EN_PAK_EN		BIT(2)
#define CAMSV_MODULE_EN_PAK_SEL		BIT(3)
#define CAMSV_MODULE_EN_IMGO_EN		BIT(4)
#define CAMSV_MODULE_EN_DB_LOAD_SOF	BIT(28)
#define CAMSV_MODULE_EN_DB_EN		BIT(30)

#define CAMSV_FMT_SEL			0x0014
#define CAMSV_FMT_RAW8			0
#define CAMSV_FMT_RAW10			1
#define CAMSV_FMT_RAW12			2
#define CAMSV_FMT_YUV422		3

#define CAMSV_INT_EN			0x0018
#define CAMSV_INT_STATUS		0x001c
#define CAMSV_INT_VS1			BIT(0)
#define CAMSV_INT_TG_ERR		BIT(4)
#define CAMSV_INT_TG_GBERR		BIT(5)
#define CAMSV_INT_TG_SOF		BIT(6)
#define CAMSV_INT_PASS1_DON		BIT(11)
#define CAMSV_INT_SW_PASS1_DON		BIT(12)
#define CAMSV_INT_IMGO_ERR		BIT(16)
#define CAMSV_INT_IMGO_OVERR		BIT(17)
#define CAMSV_INT_ERR_MASK		(CAMSV_INT_TG_ERR | CAMSV_INT_TG_GBERR | \
					 CAMSV_INT_IMGO_ERR)

#define CAMSV_SW_CTL			0x0020
#define CAMSV_SW_CTL_IMGO_RST_TRIG	BIT(0)
#define CAMSV_SW_CTL_IMGO_RST_ST	BIT(1)
#define CAMSV_SW_CTL_SW_RST		BIT(2)

#define CAMSV_FBC_IMGO_RCNT_INC		0x002c
#define CAMSV_CLK_EN			0x0030
#define CAMSV_CLK_EN_ALL		(BIT(0) | BIT(2) | BIT(15))
#define CAMSV_PAK			0x004c
#define CAMSV_SPECIAL_FUN_EN		0x0058
#define CAMSV_DCM_DIS			0x005c

#define CAMSV_TG_SEN_MODE		0x0130
#define CAMSV_TG_SEN_MODE_CMOS_EN	BIT(0)
#define CAMSV_TG_SEN_MODE_DBL_BUS0	BIT(1)
#define CAMSV_TG_SEN_MODE_DBL_BUS1	BIT(13)
#define CAMSV_TG_SEN_MODE_TIME_STP_EN	BIT(16)

#define CAMSV_TG_VF_CON			0x0134
#define CAMSV_TG_VF_CON_VFDATA_EN	BIT(0)

#define CAMSV_TG_SEN_GRAB_PXL		0x0138
#define CAMSV_TG_SEN_GRAB_LIN		0x013c
#define CAMSV_TG_FRMSIZE_ST		0x0168
#define CAMSV_TG_INTER_ST		0x016c
#define CAMSV_TG_PATH_CFG		0x01a4
#define CAMSV_PAK_CON			0x02d0

#define CAMSV_DMA_SPECIAL_FUN_EN	0x0418
#define CAMSV_IMGO_BASE_ADDR		0x0420
#define CAMSV_IMGO_OFST_ADDR		0x0428
#define CAMSV_IMGO_XSIZE		0x0430
#define CAMSV_IMGO_YSIZE		0x0434
#define CAMSV_IMGO_STRIDE		0x0438
#define CAMSV_IMGO_CON			0x043c
#define CAMSV_IMGO_CON2			0x0440
#define CAMSV_IMGO_CON3			0x0444
#define CAMSV_IMGO_CROP			0x0448

#define CAMSV_DMA_RSV1			0x07b0
#define CAMSV_DMA_RSV6			0x07c4
#define CAMSV_IMGO_FH_EN		0x0800

#define CAMSV_FBC_IMGO_CTL1		0x0a00
#define CAMSV_FBC_IMGO_CTL1_RESET	BIT(8)
#define CAMSV_FBC_IMGO_CTL1_LOCK_EN	BIT(10)
#define CAMSV_FBC_IMGO_CTL1_FBC_MODE	BIT(11)
#define CAMSV_FBC_IMGO_CTL1_FBC_EN	BIT(15)
#define CAMSV_FBC_IMGO_CTL2		0x0a04

enum mtk_seninf_pad {
	MTK_SENINF_PAD_SINK = 0,
	MTK_SENINF_PAD_SRC = 1,
	MTK_SENINF_NUM_PADS = 2,
};

struct mtk_camsys_fmt {
	u32 fourcc;
	u32 mbus_code;
	u8 bpp;		/* bytes per pixel in DRAM */
	u8 fmt_sel;	/* CAMSV_FMT_* */
	u8 mipi_dt;	/* CSI-2 Data Type */
	u8 pak_mode;	/* CAMSV_PAK[4:0] when PAK_EN=1 */
	bool unpacked;	/* true -> PAK_EN=0, PAK_SEL=1 (16-bit container) */
};

struct mtk_camsv;
struct mtk_seninf;

struct mtk_seninf_port {
	struct mtk_seninf *seninf;
	struct v4l2_subdev sd;
	struct media_pad pads[MTK_SENINF_NUM_PADS];
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *tp_ctrl;

	u32 csi_port;		/* 0=CSI0, 1=CSI1, 2=CSI2, 3=CSI3 */
	u32 seninf_idx;		/* 0=SENINF1, 4=SENINF5, ... */
	u32 mux_idx;		/* 0=MUX1, 4=MUX5, ... */
	u32 cam_mux_id;		/* 5=CAMSV2, 6=CAMSV3, 7=CAMSV4 */
	u32 num_data_lanes;
	bool is_2d1c;
	bool test_pattern;
	bool streaming;

	struct v4l2_subdev *remote_sd;
	int remote_pad;
	struct mtk_camsv *camsv;
};

struct mtk_camsv_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t dma_addr;
};

struct mtk_camsv {
	struct device *dev;
	void __iomem *base;
	int irq;
	u32 cam_mux_id;

	struct clk_bulk_data *clks;
	int num_clks;

	struct mtk_seninf *seninf;
	struct mtk_seninf_port *port;

	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue vb2_q;
	struct mutex vlock;

	struct v4l2_pix_format fmt;
	const struct mtk_camsys_fmt *active_fmt;
	u32 pix_mode;

	spinlock_t buf_lock;
	struct list_head pending_bufs;
	struct mtk_camsv_buffer *curr_buf;
	struct mtk_camsv_buffer *next_buf;
	u32 sequence;
	bool streaming;

	u32 irq_sof_cnt;
	u32 irq_done_cnt;
	u32 irq_err_cnt;
};

struct mtk_seninf {
	struct device *dev;
	void __iomem *base;
	void __iomem *mipi_rx_base;

	struct clk_bulk_data *clks;
	int num_clks;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;

	struct mutex lock;
	unsigned int stream_refcnt;

	struct mtk_seninf_port ports[MTK_SENINF_MAX_PORTS];
	unsigned int num_ports;

	struct mtk_camsv *camsvs[MTK_SENINF_MAX_PORTS];
	unsigned int num_camsvs;
};

/* Shared format table & helpers */
extern const struct mtk_camsys_fmt mtk_camsys_formats[];
extern const unsigned int mtk_camsys_num_formats;

const struct mtk_camsys_fmt *mtk_camsys_find_fmt_by_fourcc(u32 fourcc);
const struct mtk_camsys_fmt *mtk_camsys_find_fmt_by_mbus(u32 mbus_code);

/* SENINF <-> CAMSV internal helpers */
int mtk_seninf_register_camsv(struct mtk_seninf *seninf, struct mtk_camsv *camsv);
void mtk_seninf_unregister_camsv(struct mtk_seninf *seninf, struct mtk_camsv *camsv);
int mtk_seninf_port_stream(struct mtk_seninf_port *port, bool enable,
			   u32 width, u32 height,
			   const struct mtk_camsys_fmt *fmt, u32 pix_mode);
void mtk_seninf_dump_port_status(struct mtk_seninf_port *port);
bool mtk_seninf_force_test_pattern(void);

extern struct platform_driver mtk_camsv_driver;

#endif /* __MTK_MT6789_CAMSYS_H__ */
