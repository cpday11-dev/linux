// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 SENINF + MIPI_RX_ANA V4L2 Media Controller driver
 *
 * Registers media driver name "mtk-seninf" for libcamera SimplePipelineHandler
 * and binds CAMSV DMA capture components (CAMSV2/CAMSV3).
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>

#include "mtk-camsys.h"

static bool force_test_pattern;
module_param(force_test_pattern, bool, 0644);
MODULE_PARM_DESC(force_test_pattern,
		 "Force SENINF hardware test pattern generator instead of MIPI CSI-2 sensor");

bool mtk_seninf_force_test_pattern(void)
{
	return READ_ONCE(force_test_pattern);
}

static unsigned int dphy_hs_settle = 0x18;
module_param(dphy_hs_settle, uint, 0644);
MODULE_PARM_DESC(dphy_hs_settle, "MIPI D-PHY HS settle cycle count (default 0x18)");

const struct mtk_camsys_fmt mtk_camsys_formats[] = {
	/* Unpacked 10-bit Bayer in 16-bit LE container (PAK_MODE 0x0d = LSB [9:0]) */
	{
		.fourcc = V4L2_PIX_FMT_SBGGR10,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW10,
		.mipi_dt = 0x2b,
		.pak_mode = 0x0d,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGBRG10,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW10,
		.mipi_dt = 0x2b,
		.pak_mode = 0x0d,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGRBG10,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW10,
		.mipi_dt = 0x2b,
		.pak_mode = 0x0d,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SRGGB10,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW10,
		.mipi_dt = 0x2b,
		.pak_mode = 0x0d,
		.unpacked = false,
	},
	/* 8-bit Bayer */
	{
		.fourcc = V4L2_PIX_FMT_SBGGR8,
		.mbus_code = MEDIA_BUS_FMT_SBGGR8_1X8,
		.bpp = 1,
		.fmt_sel = CAMSV_FMT_RAW8,
		.mipi_dt = 0x2a,
		.pak_mode = 0x08,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGBRG8,
		.mbus_code = MEDIA_BUS_FMT_SGBRG8_1X8,
		.bpp = 1,
		.fmt_sel = CAMSV_FMT_RAW8,
		.mipi_dt = 0x2a,
		.pak_mode = 0x08,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGRBG8,
		.mbus_code = MEDIA_BUS_FMT_SGRBG8_1X8,
		.bpp = 1,
		.fmt_sel = CAMSV_FMT_RAW8,
		.mipi_dt = 0x2a,
		.pak_mode = 0x08,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SRGGB8,
		.mbus_code = MEDIA_BUS_FMT_SRGGB8_1X8,
		.bpp = 1,
		.fmt_sel = CAMSV_FMT_RAW8,
		.mipi_dt = 0x2a,
		.pak_mode = 0x08,
		.unpacked = false,
	},
	/* Unpacked 12-bit Bayer in 16-bit LE container (PAK_MODE 0x0e = LSB [11:0]) */
	{
		.fourcc = V4L2_PIX_FMT_SBGGR12,
		.mbus_code = MEDIA_BUS_FMT_SBGGR12_1X12,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW12,
		.mipi_dt = 0x2c,
		.pak_mode = 0x0e,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGBRG12,
		.mbus_code = MEDIA_BUS_FMT_SGBRG12_1X12,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW12,
		.mipi_dt = 0x2c,
		.pak_mode = 0x0e,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SGRBG12,
		.mbus_code = MEDIA_BUS_FMT_SGRBG12_1X12,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW12,
		.mipi_dt = 0x2c,
		.pak_mode = 0x0e,
		.unpacked = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_SRGGB12,
		.mbus_code = MEDIA_BUS_FMT_SRGGB12_1X12,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_RAW12,
		.mipi_dt = 0x2c,
		.pak_mode = 0x0e,
		.unpacked = false,
	},
	/* YUV422 */
	{
		.fourcc = V4L2_PIX_FMT_YUYV,
		.mbus_code = MEDIA_BUS_FMT_YUYV8_1X16,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_YUV422,
		.mipi_dt = 0x1e,
		.unpacked = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_UYVY,
		.mbus_code = MEDIA_BUS_FMT_UYVY8_1X16,
		.bpp = 2,
		.fmt_sel = CAMSV_FMT_YUV422,
		.mipi_dt = 0x1e,
		.unpacked = true,
	},
};

const unsigned int mtk_camsys_num_formats = ARRAY_SIZE(mtk_camsys_formats);

const struct mtk_camsys_fmt *mtk_camsys_find_fmt_by_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < mtk_camsys_num_formats; i++) {
		if (mtk_camsys_formats[i].fourcc == fourcc)
			return &mtk_camsys_formats[i];
	}
	return NULL;
}

const struct mtk_camsys_fmt *mtk_camsys_find_fmt_by_mbus(u32 mbus_code)
{
	unsigned int i;

	for (i = 0; i < mtk_camsys_num_formats; i++) {
		if (mtk_camsys_formats[i].mbus_code == mbus_code)
			return &mtk_camsys_formats[i];
	}
	return NULL;
}

struct mtk_seninf_async_subdev {
	struct v4l2_async_connection asc;
	struct mtk_seninf_port *port;
};

static inline void seninf_rmw(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(base + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, base + reg);
}

/*
 * MIPI_RX_ANA D-PHY programming (verified from MT6789 SeninfDrvImp).
 */
static void mtk_seninf_phya_power(struct mtk_seninf *seninf, u32 csi_port,
				  bool is_2d1c, bool on)
{
	void __iomem *ana_a = seninf->mipi_rx_base + MIPI_RX_CSI_A(csi_port);
	void __iomem *ana_b = seninf->mipi_rx_base + MIPI_RX_CSI_B(csi_port);
	void __iomem *targets[2] = { ana_a, is_2d1c ? NULL : ana_b };
	int i;

	for (i = 0; i < 2; i++) {
		if (!targets[i])
			continue;
		seninf_rmw(targets[i], MIPI_ANA_20, GENMASK(21, 16), 0);
		seninf_rmw(targets[i], MIPI_ANA_00, GENMASK(1, 0), 0);
	}
	udelay(200);

	if (!on)
		return;

	for (i = 0; i < 2; i++) {
		if (!targets[i])
			continue;
		seninf_rmw(targets[i], MIPI_ANA_00, BIT(0), BIT(0));
		udelay(30);
		seninf_rmw(targets[i], MIPI_ANA_00, BIT(1), BIT(1));
		udelay(1);
		seninf_rmw(targets[i], MIPI_ANA_20, GENMASK(21, 16),
			   GENMASK(21, 16));
		udelay(1);
	}
}

static void mtk_seninf_phya_init_block(void __iomem *ana)
{
	const u32 term_cal = 0x9;

	seninf_rmw(ana, MIPI_ANA_04, GENMASK(2, 0), 4);
	seninf_rmw(ana, MIPI_ANA_04, GENMASK(6, 4), 4 << 4);
	seninf_rmw(ana, MIPI_ANA_04, GENMASK(11, 8), 8 << 8);
	seninf_rmw(ana, MIPI_ANA_04, GENMASK(18, 16), 2 << 16);

	seninf_rmw(ana, MIPI_ANA_08, GENMASK(4, 0), 0x10);
	seninf_rmw(ana, MIPI_ANA_08, GENMASK(12, 8), 0x10 << 8);
	seninf_rmw(ana, MIPI_ANA_08, GENMASK(17, 16), 0);
	seninf_rmw(ana, MIPI_ANA_08, GENMASK(26, 24), 4 << 24);
	seninf_rmw(ana, MIPI_ANA_08, GENMASK(30, 28), 4 << 28);

	seninf_rmw(ana, MIPI_ANA_0C, GENMASK(4, 0), 0x10);
	seninf_rmw(ana, MIPI_ANA_0C, GENMASK(12, 8), 0x10 << 8);

	seninf_rmw(ana, MIPI_ANA_10, GENMASK(4, 0), 0x10);
	seninf_rmw(ana, MIPI_ANA_10, GENMASK(12, 8), 0x10 << 8);

	seninf_rmw(ana, MIPI_ANA_14, GENMASK(1, 0), 3);
	seninf_rmw(ana, MIPI_ANA_14, GENMASK(3, 2), 1 << 2);
	seninf_rmw(ana, MIPI_ANA_14, BIT(4) | BIT(5) | BIT(6),
		   BIT(4) | BIT(5) | BIT(6));
	seninf_rmw(ana, MIPI_ANA_14, GENMASK(15, 8), 0);

	seninf_rmw(ana, MIPI_ANA_24, GENMASK(31, 16), 0x3003U << 16);
	seninf_rmw(ana, MIPI_ANA_F0, GENMASK(17, 16), 2 << 16);

	seninf_rmw(ana, MIPI_ANA_00, BIT(21) | BIT(22), 0);

	seninf_rmw(ana, MIPI_ANA_18, GENMASK(29, 24), 0);
	seninf_rmw(ana, MIPI_ANA_18, GENMASK(5, 0), term_cal);
	seninf_rmw(ana, MIPI_ANA_18, GENMASK(13, 8), term_cal << 8);
	seninf_rmw(ana, MIPI_ANA_18, GENMASK(21, 16), term_cal << 16);

	seninf_rmw(ana, MIPI_ANA_1C, GENMASK(29, 24), 0);
	seninf_rmw(ana, MIPI_ANA_1C, GENMASK(5, 0), term_cal);
	seninf_rmw(ana, MIPI_ANA_1C, GENMASK(13, 8), term_cal << 8);
	seninf_rmw(ana, MIPI_ANA_1C, GENMASK(21, 16), term_cal << 16);
}

static void mtk_seninf_phya_dphy_config(struct mtk_seninf *seninf,
					u32 csi_port, bool is_2d1c)
{
	void __iomem *ana_a = seninf->mipi_rx_base + MIPI_RX_CSI_A(csi_port);
	void __iomem *ana_b = seninf->mipi_rx_base + MIPI_RX_CSI_B(csi_port);
	void __iomem *dphy = seninf->mipi_rx_base + MIPI_RX_DPHY_TOP(csi_port);
	u32 hs_settle = clamp_t(u32, dphy_hs_settle, 0x05, 0x7f);
	u32 lane;

	/* Init analog blocks (both A and B for 4D1C) */
	mtk_seninf_phya_init_block(ana_a);
	if (!is_2d1c)
		mtk_seninf_phya_init_block(ana_b);

	/* D-PHY mode: clear CPHY_EN (bit 20), enable L0..L2 D-PHY, clock on A bit 14 */
	seninf_rmw(ana_a, MIPI_ANA_00, BIT(20) | GENMASK(14, 12), BIT(14));
	seninf_rmw(ana_a, MIPI_ANA_00, GENMASK(10, 8), GENMASK(10, 8));
	/* Default EQ parameters for D-PHY */
	seninf_rmw(ana_a, MIPI_ANA_14,
		   GENMASK(15, 0),
		   (3 << 0) | (1 << 2) | BIT(4) | BIT(5) | BIT(6) | (1 << 8));

	if (!is_2d1c) {
		seninf_rmw(ana_b, MIPI_ANA_00, BIT(20) | GENMASK(14, 12), 0);
		seninf_rmw(ana_b, MIPI_ANA_00, GENMASK(10, 8), GENMASK(10, 8));
		seninf_rmw(ana_b, MIPI_ANA_14,
			   GENMASK(15, 0),
			   (3 << 0) | (1 << 2) | BIT(4) | BIT(5) | BIT(6) | (1 << 8));
	}

	/* DPHY_TOP HS settle & parameter init */
	for (lane = 0; lane < 4; lane++) {
		u32 reg = DPHY_RX_DATA_LANE0_HS_SETTLE + lane * 4;

		seninf_rmw(dphy, reg, GENMASK(23, 16) | GENMASK(7, 0),
			   (hs_settle << 16) | 0x02);
	}
	seninf_rmw(dphy, DPHY_RX_DATA_LANE0_HS_PARAM, GENMASK(23, 16), 0);
	seninf_rmw(dphy, DPHY_RX_DATA_LANE1_HS_PARAM, GENMASK(23, 16), 0);

	/* DPHY_TOP lane mapping & enable */
	if (!is_2d1c) {
		/* 4D1C: D3=4, D2=0, D1=3, D0=1, CLK0=2 */
		seninf_rmw(dphy, DPHY_RX_LANE_SELECT,
			   GENMASK(22, 20) | GENMASK(18, 16) | GENMASK(14, 12) |
			   GENMASK(10, 8) | GENMASK(2, 0),
			   (4U << 20) | (0U << 16) | (3U << 12) | (1U << 8) | 2U);
		seninf_rmw(dphy, DPHY_RX_LANE_EN,
			   GENMASK(11, 8) | BIT(1) | BIT(0),
			   GENMASK(11, 8) | BIT(0));
	} else {
		/* 2D1C: D3=5, D2=3, D1=2, D0=0, CLK1=4, CLK0=1 */
		seninf_rmw(dphy, DPHY_RX_LANE_SELECT,
			   GENMASK(22, 20) | GENMASK(18, 16) | GENMASK(14, 12) |
			   GENMASK(10, 8) | GENMASK(6, 4) | GENMASK(2, 0),
			   (5U << 20) | (3U << 16) | (2U << 12) | (0U << 8) |
			   (4U << 4) | 1U);
		seninf_rmw(dphy, DPHY_RX_LANE_EN,
			   GENMASK(11, 8) | BIT(1) | BIT(0),
			   GENMASK(11, 8) | BIT(1) | BIT(0));
	}
	seninf_rmw(dphy, DPHY_RX_LANE_SELECT, BIT(31), BIT(31));
}

static void mtk_seninf_config_mux_and_cammux(struct mtk_seninf *seninf,
					     struct mtk_seninf_port *port,
					     u32 width, u32 height,
					     const struct mtk_camsys_fmt *fmt,
					     u32 pix_mode, bool use_tp)
{
	u32 m = port->mux_idx;
	u32 cm = port->cam_mux_id;
	u32 s = port->seninf_idx;
	u32 top_mux_reg = (m < 4) ? SENINF_TOP_MUX_CTRL_0 : SENINF_TOP_MUX_CTRL_1;
	u32 top_mux_shift = (m % 4) * 8;
	u32 cm_reg = SENINF_CAM_MUX_CTRL(cm / 4);
	u32 cm_shift = (cm % 4) * 8;
	u32 opt;

	/* Route SENINF_MUX[m] <- SENINF[s] */
	seninf_rmw(seninf->base, top_mux_reg,
		   0xfU << top_mux_shift, s << top_mux_shift);

	/* Configure SENINF_MUX[m]: src = 1 (test model) or 8 (MIPI CSI-2), pix_mode */
	seninf_rmw(seninf->base, SENINF_MUX_CTRL_1(m),
		   GENMASK(3, 0) | GENMASK(9, 8),
		   (use_tp ? 1U : 8U) | ((pix_mode & 0x3) << 8));
	/* HSYNC/VSYNC polarity = 0 */
	seninf_rmw(seninf->base, SENINF_MUX_OPT(m), BIT(16) | BIT(17), 0);

	/* Soft-reset MUX pulse and enable */
	seninf_rmw(seninf->base, SENINF_MUX_CTRL_0(m), GENMASK(2, 1), GENMASK(2, 1));
	seninf_rmw(seninf->base, SENINF_MUX_CTRL_0(m), GENMASK(2, 1), 0);
	seninf_rmw(seninf->base, SENINF_MUX_CTRL_0(m), BIT(0), BIT(0));

	/* Route CAM_MUX[cm] <- SENINF_MUX[m] */
	seninf_rmw(seninf->base, cm_reg, 0xfU << cm_shift, m << cm_shift);

	/* Configure CAM_MUX VC/DT filter */
	if (use_tp) {
		opt = 0;
	} else {
		/* Match VC=0 and configured MIPI DT */
		opt = BIT(0) | BIT(1) | (0U << 8) | ((u32)fmt->mipi_dt << 16);
	}
	writel(opt, seninf->base + SENINF_CAM_MUX_OPT(cm));

	/* Configure CAM_MUX frame size checker for live diagnostics */
	seninf_rmw(seninf->base, SENINF_CAM_MUX_CHK_CTL_0(cm),
		   GENMASK(1, 0), pix_mode & 0x3);
	writel((height << 16) | (width & 0xffff),
	       seninf->base + SENINF_CAM_MUX_CHK_CTL_1(cm));

	/* Enable CAM_MUX[cm] */
	seninf_rmw(seninf->base, SENINF_CAM_MUX_EN, BIT(cm), BIT(cm));
}

static void mtk_seninf_hw_start(struct mtk_seninf *seninf,
				struct mtk_seninf_port *port,
				u32 width, u32 height,
				const struct mtk_camsys_fmt *fmt,
				u32 pix_mode, bool use_tp)
{
	u32 p = port->csi_port;
	u32 s = port->seninf_idx;
	u32 lane_mask;

	/* Route MUX & CAM_MUX first */
	mtk_seninf_config_mux_and_cammux(seninf, port, width, height, fmt,
					 pix_mode, use_tp);

	if (use_tp) {
		/* Built-in SENINF Test Model Generator (color bars) */
		u32 tm_w = width;

		seninf_rmw(seninf->base, SENINF_CTRL_CSI2_IP_EN(s), BIT(0), 0);
		seninf_rmw(seninf->base, SENINF_CTRL_TM_IP_EN(s), BIT(0), BIT(0));
		seninf_rmw(seninf->base, SENINF_CTRL(s), BIT(0), BIT(0));

		/* Pattern 0x0c (color bars), TM_EN=0 while configuring */
		seninf_rmw(seninf->base, SENINF_TG_TM_CTL(s),
			   GENMASK(8, 4) | BIT(0), 0x0cU << 4);
		writel((height << 16) | (tm_w & 0xffff),
		       seninf->base + SENINF_TG_TM_SIZE(s));
		seninf_rmw(seninf->base, SENINF_TG_TM_CLK(s), GENMASK(7, 0), 0x1f);
		writel((0x64U << 16) | 0x64U,
		       seninf->base + SENINF_TG_TM_DUM(s));
		seninf_rmw(seninf->base, SENINF_TG_TM_CTL(s), BIT(0), BIT(0));

		dev_info(seninf->dev,
			 "CSI%u test-pattern started (%ux%u, pix_mode=%u, cam_mux=%u)\n",
			 p, width, height, pix_mode, port->cam_mux_id);
		return;
	}

	/* Real MIPI CSI-2 D-PHY RX path */
	mtk_seninf_phya_power(seninf, p, port->is_2d1c, true);
	mtk_seninf_phya_dphy_config(seninf, p, port->is_2d1c);

	/* SENINF_TOP PHY_SENINF_CTL_CSIp: D-PHY 4D1C/2D1C select & enable */
	seninf_rmw(seninf->base, SENINF_TOP_PHY_SENINF_CTL(p),
		   GENMASK(9, 8) | BIT(1) | BIT(0),
		   (port->is_2d1c ? BIT(9) : 0) | BIT(0));

	/* SENINF_CSI2 configuration (D-PHY) */
	seninf_rmw(seninf->base, SENINF_CSI2_DBG_CTRL(s), BIT(17), BIT(17));
	seninf_rmw(seninf->base, SENINF_CSI2_RESYNC_MERGE_CTL(s), BIT(8), BIT(8));
	seninf_rmw(seninf->base, SENINF_CSI2_OPT(s), BIT(0), 0);
	seninf_rmw(seninf->base, SENINF_CSI2_HDR_MODE_0(s),
		   GENMASK(10, 8) | GENMASK(7, 0), 0);

	switch (port->num_data_lanes) {
	case 1:
		lane_mask = 0x1;
		break;
	case 2:
		lane_mask = 0x3;
		break;
	case 3:
		lane_mask = 0x7;
		break;
	default:
		lane_mask = 0xf;
		break;
	}
	writel(lane_mask, seninf->base + SENINF_CSI2_EN(s));

	/* Enable CSI2 IP path & SENINF core */
	seninf_rmw(seninf->base, SENINF_CTRL_TM_IP_EN(s), BIT(0), 0);
	seninf_rmw(seninf->base, SENINF_CTRL_CSI2_IP_EN(s), BIT(0), BIT(0));
	seninf_rmw(seninf->base, SENINF_CTRL(s), BIT(0), BIT(0));

	dev_dbg(seninf->dev,
		"CSI%u MIPI RX started (seninf=%u, mux=%u, cam_mux=%u, lanes=%u, dt=0x%02x, %ux%u)\n",
		p, s, port->mux_idx, port->cam_mux_id, port->num_data_lanes,
		fmt->mipi_dt, width, height);
}

static void mtk_seninf_hw_stop(struct mtk_seninf *seninf,
			       struct mtk_seninf_port *port, bool use_tp)
{
	u32 p = port->csi_port;
	u32 s = port->seninf_idx;
	u32 m = port->mux_idx;
	u32 cm = port->cam_mux_id;

	seninf_rmw(seninf->base, SENINF_CAM_MUX_EN, BIT(cm), 0);
	seninf_rmw(seninf->base, SENINF_MUX_CTRL_0(m), BIT(0), 0);

	if (use_tp) {
		seninf_rmw(seninf->base, SENINF_TG_TM_CTL(s), BIT(0), 0);
		seninf_rmw(seninf->base, SENINF_CTRL_TM_IP_EN(s), BIT(0), 0);
	} else {
		writel(0, seninf->base + SENINF_CSI2_EN(s));
		seninf_rmw(seninf->base, SENINF_CTRL_CSI2_IP_EN(s), BIT(0), 0);
		seninf_rmw(seninf->base, SENINF_TOP_PHY_SENINF_CTL(p), BIT(0), 0);
		mtk_seninf_phya_power(seninf, p, port->is_2d1c, false);
	}
	seninf_rmw(seninf->base, SENINF_CTRL(s), BIT(0), 0);
}

void mtk_seninf_dump_port_status(struct mtk_seninf_port *port)
{
	struct mtk_seninf *seninf = port->seninf;
	u32 s = port->seninf_idx;
	u32 m = port->mux_idx;
	u32 cm = port->cam_mux_id;
	u32 chk_res, csi2_irq, mux_ctl0, mux_ctl1, cm_en;

	chk_res = readl(seninf->base + SENINF_CAM_MUX_CHK_RES(cm));
	csi2_irq = readl(seninf->base + SENINF_CSI2_IRQ_STATUS(s));
	mux_ctl0 = readl(seninf->base + SENINF_MUX_CTRL_0(m));
	mux_ctl1 = readl(seninf->base + SENINF_MUX_CTRL_1(m));
	cm_en = readl(seninf->base + SENINF_CAM_MUX_EN);

	dev_info(seninf->dev,
		 "CSI%u status: cam_mux[%u] chk_res=%ux%u (0x%08x) csi2_irq=0x%08x mux=0x%x/0x%x cm_en=0x%x\n",
		 port->csi_port, cm, chk_res & 0xffff, chk_res >> 16, chk_res,
		 csi2_irq, mux_ctl0, mux_ctl1, cm_en);
}

int mtk_seninf_port_stream(struct mtk_seninf_port *port, bool enable,
			   u32 width, u32 height,
			   const struct mtk_camsys_fmt *fmt, u32 pix_mode)
{
	struct mtk_seninf *seninf = port->seninf;
	bool use_tp = port->test_pattern || mtk_seninf_force_test_pattern();
	int ret = 0;

	mutex_lock(&seninf->lock);

	if (enable) {
		if (port->streaming) {
			mutex_unlock(&seninf->lock);
			return 0;
		}

		if (!use_tp && !port->remote_sd) {
			dev_err(seninf->dev,
				"CSI%u: no linked camera sensor (set test_pattern=1 for TPG)\n",
				port->csi_port);
			mutex_unlock(&seninf->lock);
			return -ENODEV;
		}

		ret = pm_runtime_resume_and_get(seninf->dev);
		if (ret < 0) {
			mutex_unlock(&seninf->lock);
			return ret;
		}

		mtk_seninf_hw_start(seninf, port, width, height, fmt,
				    pix_mode, use_tp);

		if (!use_tp && port->remote_sd) {
			ret = v4l2_subdev_enable_streams(port->remote_sd,
							 port->remote_pad,
							 BIT_ULL(0));
			if (ret) {
				dev_err(seninf->dev,
					"CSI%u: sensor stream on failed: %d\n",
					port->csi_port, ret);
				mtk_seninf_hw_stop(seninf, port, use_tp);
				pm_runtime_put_sync(seninf->dev);
				mutex_unlock(&seninf->lock);
				return ret;
			}
		}

		port->streaming = true;
		seninf->stream_refcnt++;
	} else {
		if (!port->streaming) {
			mutex_unlock(&seninf->lock);
			return 0;
		}

		if (!use_tp && port->remote_sd)
			v4l2_subdev_disable_streams(port->remote_sd,
						    port->remote_pad,
						    BIT_ULL(0));

		mtk_seninf_hw_stop(seninf, port, use_tp);
		port->streaming = false;
		if (seninf->stream_refcnt)
			seninf->stream_refcnt--;
		pm_runtime_put_sync(seninf->dev);
	}

	mutex_unlock(&seninf->lock);
	return ret;
}

/* Subdev controls (Test Pattern) */
static const char * const mtk_seninf_tp_menu[] = {
	"Disabled",
	"Color Bars",
};

static int mtk_seninf_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_seninf_port *port =
		container_of(ctrl->handler, struct mtk_seninf_port, ctrl_handler);

	if (ctrl->id == V4L2_CID_TEST_PATTERN)
		port->test_pattern = (ctrl->val != 0);

	return 0;
}

static const struct v4l2_ctrl_ops mtk_seninf_ctrl_ops = {
	.s_ctrl = mtk_seninf_s_ctrl,
};

/* Subdev pad operations */
static int mtk_seninf_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt;

	fmt = v4l2_subdev_state_get_format(state, MTK_SENINF_PAD_SINK);
	fmt->width = MTK_CAMSYS_DEF_WIDTH;
	fmt->height = MTK_CAMSYS_DEF_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, MTK_SENINF_PAD_SRC) = *fmt;
	return 0;
}

static int mtk_seninf_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= mtk_camsys_num_formats)
		return -EINVAL;

	code->code = mtk_camsys_formats[code->index].mbus_code;
	return 0;
}

static int mtk_seninf_enum_frame_size(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || !mtk_camsys_find_fmt_by_mbus(fse->code))
		return -EINVAL;

	fse->min_width = MTK_CAMSYS_MIN_WIDTH;
	fse->max_width = MTK_CAMSYS_MAX_WIDTH;
	fse->min_height = MTK_CAMSYS_MIN_HEIGHT;
	fse->max_height = MTK_CAMSYS_MAX_HEIGHT;
	return 0;
}

static int mtk_seninf_set_fmt(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *sink_fmt, *src_fmt;
	const struct mtk_camsys_fmt *cfmt;

	sink_fmt = v4l2_subdev_state_get_format(state, MTK_SENINF_PAD_SINK);
	src_fmt = v4l2_subdev_state_get_format(state, MTK_SENINF_PAD_SRC);

	if (fmt->pad == MTK_SENINF_PAD_SRC) {
		fmt->format = *src_fmt;
		return 0;
	}

	cfmt = mtk_camsys_find_fmt_by_mbus(fmt->format.code);
	if (!cfmt)
		cfmt = &mtk_camsys_formats[0];

	sink_fmt->width = clamp_t(u32, fmt->format.width & ~1U,
				  MTK_CAMSYS_MIN_WIDTH, MTK_CAMSYS_MAX_WIDTH);
	sink_fmt->height = clamp_t(u32, fmt->format.height & ~1U,
				   MTK_CAMSYS_MIN_HEIGHT, MTK_CAMSYS_MAX_HEIGHT);
	sink_fmt->code = cfmt->mbus_code;
	sink_fmt->field = V4L2_FIELD_NONE;
	sink_fmt->colorspace = (cfmt->fmt_sel == CAMSV_FMT_YUV422) ?
			       V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_RAW;

	*src_fmt = *sink_fmt;
	fmt->format = *sink_fmt;
	return 0;
}

static const struct v4l2_subdev_pad_ops mtk_seninf_pad_ops = {
	.enum_mbus_code = mtk_seninf_enum_mbus_code,
	.enum_frame_size = mtk_seninf_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_internal_ops mtk_seninf_internal_ops = {
	.init_state = mtk_seninf_init_state,
};

static const struct v4l2_subdev_ops mtk_seninf_subdev_ops = {
	.pad = &mtk_seninf_pad_ops,
};

static const struct media_entity_operations mtk_seninf_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* Async notifier callbacks for sensor subdevs */
static int mtk_seninf_async_bound(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asc)
{
	struct mtk_seninf *seninf =
		container_of(notifier, struct mtk_seninf, notifier);
	struct mtk_seninf_async_subdev *asd =
		container_of(asc, struct mtk_seninf_async_subdev, asc);
	struct mtk_seninf_port *port = asd->port;
	int src_pad, ret;

	src_pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					      MEDIA_PAD_FL_SOURCE);
	if (src_pad < 0)
		src_pad = 0;

	ret = media_create_pad_link(&sd->entity, src_pad,
				    &port->sd.entity, MTK_SENINF_PAD_SINK,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret) {
		dev_err(seninf->dev, "failed to link %s -> %s: %d\n",
			sd->name, port->sd.name, ret);
		return ret;
	}

	port->remote_sd = sd;
	port->remote_pad = src_pad;

	dev_info(seninf->dev, "bound camera sensor %s to CSI%u (cam_mux=%u)\n",
		 sd->name, port->csi_port, port->cam_mux_id);
	return 0;
}

static void mtk_seninf_async_unbind(struct v4l2_async_notifier *notifier,
				    struct v4l2_subdev *sd,
				    struct v4l2_async_connection *asc)
{
	struct mtk_seninf_async_subdev *asd =
		container_of(asc, struct mtk_seninf_async_subdev, asc);

	asd->port->remote_sd = NULL;
}

static int mtk_seninf_async_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_seninf *seninf =
		container_of(notifier, struct mtk_seninf, notifier);

	return v4l2_device_register_subdev_nodes(&seninf->v4l2_dev);
}

static const struct v4l2_async_notifier_operations mtk_seninf_async_ops = {
	.bound = mtk_seninf_async_bound,
	.unbind = mtk_seninf_async_unbind,
	.complete = mtk_seninf_async_complete,
};

int mtk_seninf_register_camsv(struct mtk_seninf *seninf, struct mtk_camsv *camsv)
{
	if (seninf->num_camsvs >= MTK_SENINF_MAX_PORTS)
		return -ENOSPC;

	seninf->camsvs[seninf->num_camsvs++] = camsv;
	camsv->seninf = seninf;
	return 0;
}

void mtk_seninf_unregister_camsv(struct mtk_seninf *seninf, struct mtk_camsv *camsv)
{
	unsigned int i;

	for (i = 0; i < seninf->num_camsvs; i++) {
		if (seninf->camsvs[i] == camsv) {
			seninf->camsvs[i] = NULL;
			break;
		}
	}
	camsv->seninf = NULL;
}

static int mtk_seninf_init_port(struct mtk_seninf *seninf,
				struct mtk_seninf_port *port,
				u32 csi_port, u32 cam_mux_id,
				u32 num_lanes, bool is_2d1c)
{
	struct v4l2_subdev *sd = &port->sd;
	int ret;

	port->seninf = seninf;
	port->csi_port = csi_port;
	port->seninf_idx = csi_port * 2;
	port->mux_idx = csi_port * 2;
	port->cam_mux_id = cam_mux_id;
	port->num_data_lanes = num_lanes ? num_lanes : 4;
	port->is_2d1c = is_2d1c;

	v4l2_subdev_init(sd, &mtk_seninf_subdev_ops);
	sd->internal_ops = &mtk_seninf_internal_ops;
	sd->owner = THIS_MODULE;
	sd->dev = seninf->dev;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	snprintf(sd->name, sizeof(sd->name), "mtk-seninf-csi%u", csi_port);

	v4l2_ctrl_handler_init(&port->ctrl_handler, 1);
	port->tp_ctrl = v4l2_ctrl_new_std_menu_items(&port->ctrl_handler,
						     &mtk_seninf_ctrl_ops,
						     V4L2_CID_TEST_PATTERN,
						     ARRAY_SIZE(mtk_seninf_tp_menu) - 1,
						     0, 0, mtk_seninf_tp_menu);
	if (port->ctrl_handler.error) {
		ret = port->ctrl_handler.error;
		v4l2_ctrl_handler_free(&port->ctrl_handler);
		return ret;
	}
	sd->ctrl_handler = &port->ctrl_handler;

	sd->entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	sd->entity.ops = &mtk_seninf_entity_ops;
	port->pads[MTK_SENINF_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	port->pads[MTK_SENINF_PAD_SRC].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sd->entity, MTK_SENINF_NUM_PADS, port->pads);
	if (ret) {
		v4l2_ctrl_handler_free(&port->ctrl_handler);
		return ret;
	}

	ret = v4l2_subdev_init_finalize(sd);
	if (ret) {
		media_entity_cleanup(&sd->entity);
		v4l2_ctrl_handler_free(&port->ctrl_handler);
		return ret;
	}

	ret = v4l2_device_register_subdev(&seninf->v4l2_dev, sd);
	if (ret) {
		v4l2_subdev_cleanup(sd);
		media_entity_cleanup(&sd->entity);
		v4l2_ctrl_handler_free(&port->ctrl_handler);
		return ret;
	}

	return 0;
}

static int mtk_seninf_parse_ports(struct mtk_seninf *seninf)
{
	struct fwnode_handle *fwnode = dev_fwnode(seninf->dev);
	struct fwnode_handle *ep = NULL;
	unsigned int async_cnt = 0;
	int ret;

	v4l2_async_nf_init(&seninf->notifier, &seninf->v4l2_dev);
	seninf->notifier.ops = &mtk_seninf_async_ops;

	fwnode_graph_for_each_endpoint(fwnode, ep) {
		struct v4l2_fwnode_endpoint vep = {
			.bus_type = V4L2_MBUS_CSI2_DPHY,
		};
		struct fwnode_handle *remote;
		struct mtk_seninf_port *port;
		struct mtk_seninf_async_subdev *asd;
		u32 csi_port, cam_mux_id;

		if (seninf->num_ports >= MTK_SENINF_MAX_PORTS)
			break;

		ret = v4l2_fwnode_endpoint_parse(ep, &vep);
		if (ret)
			continue;

		csi_port = vep.base.port;
		if (csi_port >= MTK_SENINF_MAX_PORTS)
			continue;

		/* Default CAM_MUX assignment matching MT6789 CAMSV2/3/4 */
		cam_mux_id = (csi_port == 0) ? 5 :
			     (csi_port == 2) ? 6 : 7;

		port = &seninf->ports[seninf->num_ports];
		ret = mtk_seninf_init_port(seninf, port, csi_port, cam_mux_id,
					   vep.bus.mipi_csi2.num_data_lanes,
					   false);
		if (ret) {
			fwnode_handle_put(ep);
			goto err_clean;
		}
		seninf->num_ports++;

		remote = fwnode_graph_get_remote_port_parent(ep);
		if (remote && fwnode_device_is_available(remote)) {
			asd = v4l2_async_nf_add_fwnode_remote(&seninf->notifier,
							      ep,
							      struct mtk_seninf_async_subdev);
			if (IS_ERR(asd)) {
				fwnode_handle_put(remote);
				fwnode_handle_put(ep);
				ret = PTR_ERR(asd);
				goto err_clean;
			}
			asd->port = port;
			async_cnt++;
		}
		fwnode_handle_put(remote);
	}

	/*
	 * If no sensor endpoints are populated yet in DT (e.g. during initial
	 * hardware bring-up), still create CSI0/CSI2 bridge subdevs so the
	 * built-in SENINF test pattern generator can drive CAMSV2/CAMSV3.
	 */
	if (seninf->num_ports == 0) {
		static const u32 def_csi[2] = { 0, 2 };
		static const u32 def_mux[2] = { 5, 6 };
		unsigned int i;

		for (i = 0; i < 2; i++) {
			ret = mtk_seninf_init_port(seninf, &seninf->ports[i],
						   def_csi[i], def_mux[i],
						   4, false);
			if (ret)
				goto err_clean;
			seninf->num_ports++;
		}
	}

	if (async_cnt > 0) {
		ret = v4l2_async_nf_register(&seninf->notifier);
		if (ret)
			goto err_clean;
	} else {
		ret = v4l2_device_register_subdev_nodes(&seninf->v4l2_dev);
		if (ret)
			goto err_clean;
	}

	return 0;

err_clean:
	v4l2_async_nf_cleanup(&seninf->notifier);
	return ret;
}

static int mtk_seninf_master_bind(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);
	unsigned int i, j;
	int ret;

	seninf->mdev.dev = dev;
	strscpy(seninf->mdev.driver_name, MTK_SENINF_DRIVER_NAME,
		sizeof(seninf->mdev.driver_name));
	strscpy(seninf->mdev.model, "MT6789 Camera Subsystem",
		sizeof(seninf->mdev.model));
	media_device_init(&seninf->mdev);

	seninf->v4l2_dev.mdev = &seninf->mdev;
	ret = v4l2_device_register(dev, &seninf->v4l2_dev);
	if (ret) {
		media_device_cleanup(&seninf->mdev);
		return ret;
	}

	ret = component_bind_all(dev, seninf);
	if (ret)
		goto err_v4l2;

	ret = mtk_seninf_parse_ports(seninf);
	if (ret)
		goto err_unbind;

	/* Link each SENINF CSI port subdev to its matching CAMSV capture node */
	for (i = 0; i < seninf->num_ports; i++) {
		struct mtk_seninf_port *port = &seninf->ports[i];

		for (j = 0; j < seninf->num_camsvs; j++) {
			struct mtk_camsv *camsv = seninf->camsvs[j];

			if (!camsv || camsv->cam_mux_id != port->cam_mux_id)
				continue;

			port->camsv = camsv;
			camsv->port = port;
			ret = media_create_pad_link(&port->sd.entity,
						    MTK_SENINF_PAD_SRC,
						    &camsv->vdev.entity, 0,
						    MEDIA_LNK_FL_ENABLED |
						    MEDIA_LNK_FL_IMMUTABLE);
			if (ret)
				goto err_ports;
			break;
		}
	}

	ret = media_device_register(&seninf->mdev);
	if (ret)
		goto err_ports;

	dev_info(dev, "MT6789 SENINF registered (%u ports, %u CAMSV engines)\n",
		 seninf->num_ports, seninf->num_camsvs);
	return 0;

err_ports:
	v4l2_async_nf_unregister(&seninf->notifier);
	v4l2_async_nf_cleanup(&seninf->notifier);
	for (i = 0; i < seninf->num_ports; i++) {
		struct mtk_seninf_port *port = &seninf->ports[i];

		v4l2_device_unregister_subdev(&port->sd);
		v4l2_subdev_cleanup(&port->sd);
		media_entity_cleanup(&port->sd.entity);
		v4l2_ctrl_handler_free(&port->ctrl_handler);
	}
	seninf->num_ports = 0;
err_unbind:
	component_unbind_all(dev, seninf);
err_v4l2:
	v4l2_device_unregister(&seninf->v4l2_dev);
	media_device_cleanup(&seninf->mdev);
	return ret;
}

static void mtk_seninf_master_unbind(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);
	unsigned int i;

	media_device_unregister(&seninf->mdev);
	v4l2_async_nf_unregister(&seninf->notifier);
	v4l2_async_nf_cleanup(&seninf->notifier);

	for (i = 0; i < seninf->num_ports; i++) {
		struct mtk_seninf_port *port = &seninf->ports[i];

		v4l2_device_unregister_subdev(&port->sd);
		v4l2_subdev_cleanup(&port->sd);
		media_entity_cleanup(&port->sd.entity);
		v4l2_ctrl_handler_free(&port->ctrl_handler);
	}
	seninf->num_ports = 0;

	component_unbind_all(dev, seninf);
	v4l2_device_unregister(&seninf->v4l2_dev);
	media_device_cleanup(&seninf->mdev);
}

static const struct component_master_ops mtk_seninf_master_ops = {
	.bind = mtk_seninf_master_bind,
	.unbind = mtk_seninf_master_unbind,
};

static int mtk_seninf_compare_of(struct device *dev, void *data)
{
	return dev->of_node == data;
}

static void mtk_seninf_release_of(struct device *dev, void *data)
{
	of_node_put(data);
}

static int mtk_seninf_runtime_resume(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(seninf->num_clks, seninf->clks);
}

static int mtk_seninf_runtime_suspend(struct device *dev)
{
	struct mtk_seninf *seninf = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(seninf->num_clks, seninf->clks);
	return 0;
}

static const struct dev_pm_ops mtk_seninf_pm_ops = {
	RUNTIME_PM_OPS(mtk_seninf_runtime_suspend,
		       mtk_seninf_runtime_resume, NULL)
};

static int mtk_seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct component_match *match = NULL;
	struct mtk_seninf *seninf;
	int i, count, ret;

	seninf = devm_kzalloc(dev, sizeof(*seninf), GFP_KERNEL);
	if (!seninf)
		return -ENOMEM;

	seninf->dev = dev;
	mutex_init(&seninf->lock);
	platform_set_drvdata(pdev, seninf);

	seninf->base = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(seninf->base))
		return dev_err_probe(dev, PTR_ERR(seninf->base),
				     "failed to map seninf registers\n");

	seninf->mipi_rx_base = devm_platform_ioremap_resource_byname(pdev, "mipi_rx_ana");
	if (IS_ERR(seninf->mipi_rx_base))
		return dev_err_probe(dev, PTR_ERR(seninf->mipi_rx_base),
				     "failed to map mipi_rx_ana registers\n");

	seninf->num_clks = devm_clk_bulk_get_all(dev, &seninf->clks);
	if (seninf->num_clks < 0)
		return dev_err_probe(dev, seninf->num_clks,
				     "failed to get seninf clocks\n");

	count = of_count_phandle_with_args(dev->of_node, "mediatek,camsvs", NULL);
	if (count <= 0)
		return dev_err_probe(dev, -ENODEV,
				     "missing mediatek,camsvs phandles\n");

	for (i = 0; i < count && i < MTK_SENINF_MAX_PORTS; i++) {
		struct device_node *np;

		np = of_parse_phandle(dev->of_node, "mediatek,camsvs", i);
		if (!np)
			continue;
		if (!of_device_is_available(np)) {
			of_node_put(np);
			continue;
		}
		component_match_add_release(dev, &match, mtk_seninf_release_of,
					    mtk_seninf_compare_of, np);
	}

	if (!match)
		return dev_err_probe(dev, -ENODEV, "no active CAMSV nodes\n");

	/* Keep CAM power domain off while idle */
	pm_runtime_enable(dev);

	ret = component_master_add_with_match(dev, &mtk_seninf_master_ops, match);
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	return 0;
}

static void mtk_seninf_remove(struct platform_device *pdev)
{
	component_master_del(&pdev->dev, &mtk_seninf_master_ops);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt6789-seninf" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver mtk_seninf_driver = {
	.probe = mtk_seninf_probe,
	.remove = mtk_seninf_remove,
	.driver = {
		.name = MTK_SENINF_DRIVER_NAME,
		.of_match_table = mtk_seninf_of_match,
		.pm = pm_ptr(&mtk_seninf_pm_ops),
	},
};

static struct platform_driver * const mtk_camsys_drivers[] = {
	&mtk_camsv_driver,
	&mtk_seninf_driver,
};

static int __init mtk_camsys_init(void)
{
	return platform_register_drivers(mtk_camsys_drivers,
					 ARRAY_SIZE(mtk_camsys_drivers));
}

static void __exit mtk_camsys_exit(void)
{
	platform_unregister_drivers(mtk_camsys_drivers,
				    ARRAY_SIZE(mtk_camsys_drivers));
}

module_init(mtk_camsys_init);
module_exit(mtk_camsys_exit);

MODULE_AUTHOR("cpday11-dev");
MODULE_DESCRIPTION("MediaTek MT6789 Camera Subsystem (SENINF + CAMSV) driver");
MODULE_LICENSE("GPL");
