// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 CAMSV raw video capture DMA component driver
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk-camsys.h"

static inline struct mtk_camsv_buffer *to_camsv_buf(struct vb2_v4l2_buffer *vbuf)
{
	return container_of(vbuf, struct mtk_camsv_buffer, vb);
}

static inline void camsv_rmw(struct mtk_camsv *camsv, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl(camsv->base + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, camsv->base + reg);
}

static void mtk_camsv_program_buf(struct mtk_camsv *camsv,
				  struct mtk_camsv_buffer *buf)
{
	/*
	 * MT6789 larb13 lives in IOMMU Region 2 (8G..12G); mtk-smi configures
	 * BANK_SEL=2 in SMI_LARB_NONSEC_CON so hardware prepends bits [33:32].
	 * CAMSV_IMGO_BASE_ADDR takes the lower 32 bits of the IOVA.
	 */
	writel(lower_32_bits(buf->dma_addr), camsv->base + CAMSV_IMGO_BASE_ADDR);
	writel(0, camsv->base + CAMSV_IMGO_OFST_ADDR);
	/* Ensure address reaches hardware before incrementing FBC read count */
	wmb();
	camsv_rmw(camsv, CAMSV_FBC_IMGO_RCNT_INC, BIT(0), BIT(0));
}

static void mtk_camsv_sw_reset(struct mtk_camsv *camsv)
{
	u32 val;

	writel(0, camsv->base + CAMSV_SW_CTL);
	writel(CAMSV_SW_CTL_IMGO_RST_TRIG, camsv->base + CAMSV_SW_CTL);
	readl_poll_timeout_atomic(camsv->base + CAMSV_SW_CTL, val,
				  val & CAMSV_SW_CTL_IMGO_RST_ST, 10, 5000);
	writel(CAMSV_SW_CTL_SW_RST, camsv->base + CAMSV_SW_CTL);
	udelay(10);
	writel(0, camsv->base + CAMSV_SW_CTL);
}

static u32 mtk_camsv_bus_size_flags(u32 pix_mode, u32 bpp)
{
	/*
	 * Match stock DMAO_CAMSV_B::BusSizeCal(): IMGO bus beat width must
	 * match bytes-per-clock (bpp << pix_mode), otherwise unused bytes in
	 * each beat are zero-padded between pixels.
	 */
	u32 bytes_per_clk = clamp_t(u32, bpp << pix_mode, 1U, 16U);

	return 0x08000000U | ((bytes_per_clk - 1U) << 16);
}

static void mtk_camsv_hw_config(struct mtk_camsv *camsv)
{
	const struct mtk_camsys_fmt *cfmt = camsv->active_fmt;
	u32 w = camsv->fmt.width;
	u32 h = camsv->fmt.height;
	u32 stride = camsv->fmt.bytesperline;
	u32 xsize = w * cfmt->bpp;
	u32 pix_mode = camsv->pix_mode;
	u32 mod_en, pak, sen_mode;
	u32 con, con2, con3;

	/* Reset CAMSV before programming registers (matches stock CAMSV_TOP_CTRL) */
	mtk_camsv_sw_reset(camsv);

	/* Clear special function & DCM disable bits matching stock CAMSV_TOP_CTRL */
	camsv_rmw(camsv, CAMSV_SPECIAL_FUN_EN, BIT(7), 0);
	camsv_rmw(camsv, CAMSV_DCM_DIS, BIT(0), 0);

	/* Format selection */
	writel(cfmt->fmt_sel, camsv->base + CAMSV_FMT_SEL);

	/* Interrupt mask: VS1, TG err/gberr/SOF, PASS1_DON, IMGO err */
	writel(CAMSV_INT_VS1 | CAMSV_INT_TG_ERR | CAMSV_INT_TG_GBERR |
	       CAMSV_INT_TG_SOF | CAMSV_INT_PASS1_DON | CAMSV_INT_SW_PASS1_DON |
	       CAMSV_INT_IMGO_ERR,
	       camsv->base + CAMSV_INT_EN);
	/* Read-to-clear stale interrupts */
	(void)readl(camsv->base + CAMSV_INT_STATUS);

	/* Module enable & packer configuration */
	mod_en = CAMSV_MODULE_EN_TG_EN | CAMSV_MODULE_EN_IMGO_EN |
		 CAMSV_MODULE_EN_DB_LOAD_SOF | CAMSV_MODULE_EN_DB_EN;
	if (cfmt->unpacked) {
		mod_en |= CAMSV_MODULE_EN_PAK_SEL;
		pak = (pix_mode & 0x3) << 5;
	} else {
		mod_en |= CAMSV_MODULE_EN_PAK_EN;
		pak = ((pix_mode & 0x3) << 5) | (cfmt->pak_mode & 0x1f);
		camsv_rmw(camsv, CAMSV_PAK_CON, GENMASK(20, 16), 0x0eU << 16);
	}
	writel(mod_en, camsv->base + CAMSV_MODULE_EN);
	writel(pak, camsv->base + CAMSV_PAK);

	/* Disable frame header DMA and set DMA reserved tuning registers */
	writel(0, camsv->base + CAMSV_IMGO_FH_EN);
	camsv_rmw(camsv, CAMSV_DMA_RSV1, BIT(31), 0);
	writel(0xffffffff, camsv->base + CAMSV_DMA_RSV6);

	/* TG setup: DBL_DATA_BUS=BIT(1), DBL_DATA_BUS1=BIT(13), TIME_STP_EN=BIT(16) */
	sen_mode = CAMSV_TG_SEN_MODE_CMOS_EN | CAMSV_TG_SEN_MODE_TIME_STP_EN;
	if (pix_mode & BIT(0))
		sen_mode |= CAMSV_TG_SEN_MODE_DBL_BUS0;
	if (pix_mode & BIT(1))
		sen_mode |= CAMSV_TG_SEN_MODE_DBL_BUS1;
	writel(sen_mode, camsv->base + CAMSV_TG_SEN_MODE);
	writel(0, camsv->base + CAMSV_TG_PATH_CFG);
	writel((w << 16) | 0, camsv->base + CAMSV_TG_SEN_GRAB_PXL);
	writel((h << 16) | 0, camsv->base + CAMSV_TG_SEN_GRAB_LIN);

	/* IMGO DMA setup matching stock DMAO_CAMSV_B::_config() */
	if (camsv->cam_mux_id == 3) {
		con = 0x80000500;
		con2 = 0x028001e0;
		con3 = 0x014000a0;
	} else if (camsv->cam_mux_id == 4) {
		con = 0x80000300;
		con2 = 0x01800120;
		con3 = 0x00c00060;
	} else {
		con = 0x80000080;
		con2 = 0x00400030;
		con3 = 0x00200010;
	}
	writel(xsize - 1, camsv->base + CAMSV_IMGO_XSIZE);
	writel(h - 1, camsv->base + CAMSV_IMGO_YSIZE);
	writel(stride | mtk_camsv_bus_size_flags(pix_mode, cfmt->bpp),
	       camsv->base + CAMSV_IMGO_STRIDE);
	writel(con, camsv->base + CAMSV_IMGO_CON);
	writel(con2, camsv->base + CAMSV_IMGO_CON2);
	writel(con3, camsv->base + CAMSV_IMGO_CON3);
	writel(0, camsv->base + CAMSV_IMGO_CROP);

	/* Reset and enable FBC in SW-controlled mode */
	writel(0, camsv->base + CAMSV_FBC_IMGO_CTL1);
	writel(CAMSV_FBC_IMGO_CTL1_RESET, camsv->base + CAMSV_FBC_IMGO_CTL1);
	writel(CAMSV_FBC_IMGO_CTL1_FBC_MODE | CAMSV_FBC_IMGO_CTL1_FBC_EN,
	       camsv->base + CAMSV_FBC_IMGO_CTL1);

	/* Enable CAMSV internal datapath clocks AFTER reset & config */
	writel(CAMSV_CLK_EN_ALL, camsv->base + CAMSV_CLK_EN);
}

static void mtk_camsv_latch_and_enable(struct mtk_camsv *camsv)
{
	/* Toggle DB_EN 0 -> 1 to latch initial shadow registers */
	camsv_rmw(camsv, CAMSV_MODULE_EN, CAMSV_MODULE_EN_DB_EN, 0);
	camsv_rmw(camsv, CAMSV_MODULE_EN, CAMSV_MODULE_EN_DB_EN,
		  CAMSV_MODULE_EN_DB_EN);

	/* Start viewfinder continuous capture */
	writel(CAMSV_TG_VF_CON_VFDATA_EN, camsv->base + CAMSV_TG_VF_CON);
}

static void mtk_camsv_hw_stop(struct mtk_camsv *camsv)
{
	writel(0, camsv->base + CAMSV_TG_VF_CON);
	writel(0, camsv->base + CAMSV_INT_EN);
	(void)readl(camsv->base + CAMSV_INT_STATUS);
	mtk_camsv_sw_reset(camsv);
	writel(0, camsv->base + CAMSV_MODULE_EN);
	writel(0, camsv->base + CAMSV_CLK_EN);
}

static irqreturn_t mtk_camsv_irq(int irq, void *dev_id)
{
	struct mtk_camsv *camsv = dev_id;
	struct mtk_camsv_buffer *done_buf = NULL;
	unsigned long flags;
	u32 status;

	/* CAMSV_INT_STATUS is read-to-clear */
	status = readl(camsv->base + CAMSV_INT_STATUS);
	if (!status)
		return IRQ_NONE;

	spin_lock_irqsave(&camsv->buf_lock, flags);

	if (!camsv->streaming) {
		spin_unlock_irqrestore(&camsv->buf_lock, flags);
		return IRQ_HANDLED;
	}

	if (status & CAMSV_INT_ERR_MASK) {
		camsv->irq_err_cnt++;
		if (camsv->irq_err_cnt <= 5) {
			dev_warn(camsv->dev,
				 "CAMSV IRQ err=0x%08x frmsize=0x%08x inter=0x%08x fbc2=0x%08x clken=0x%08x stride=0x%08x mod=0x%08x pak=0x%08x\n",
				 status,
				 readl(camsv->base + CAMSV_TG_FRMSIZE_ST),
				 readl(camsv->base + CAMSV_TG_INTER_ST),
				 readl(camsv->base + CAMSV_FBC_IMGO_CTL2),
				 readl(camsv->base + CAMSV_CLK_EN),
				 readl(camsv->base + CAMSV_IMGO_STRIDE),
				 readl(camsv->base + CAMSV_MODULE_EN),
				 readl(camsv->base + CAMSV_PAK));
		}
		/* Prevent IRQ storms (matching stock ISP_Irq_CAMSV error masking) */
		if (camsv->irq_err_cnt >= 5)
			camsv_rmw(camsv, CAMSV_INT_EN,
				  status & CAMSV_INT_ERR_MASK, 0);
	}

	/* Handle frame completion before SOF if both arrive in the same IRQ */
	if (status & CAMSV_INT_PASS1_DON) {
		camsv->irq_done_cnt++;
		if (camsv->curr_buf) {
			done_buf = camsv->curr_buf;
			camsv->curr_buf = NULL;
		}
	}

	if (status & CAMSV_INT_TG_SOF) {
		camsv->irq_sof_cnt++;
		if (camsv->next_buf) {
			/*
			 * Hardware just latched next_buf at SOF. If an older
			 * curr_buf somehow missed PASS1_DON, recycle it safely.
			 */
			if (camsv->curr_buf)
				list_add(&camsv->curr_buf->list, &camsv->pending_bufs);
			camsv->curr_buf = camsv->next_buf;
			camsv->next_buf = NULL;
		}

		if (!camsv->next_buf && !list_empty(&camsv->pending_bufs)) {
			camsv->next_buf = list_first_entry(&camsv->pending_bufs,
							   struct mtk_camsv_buffer,
							   list);
			list_del(&camsv->next_buf->list);
			mtk_camsv_program_buf(camsv, camsv->next_buf);
		}
	}

	spin_unlock_irqrestore(&camsv->buf_lock, flags);

	if (done_buf) {
		done_buf->vb.vb2_buf.timestamp = ktime_get_ns();
		done_buf->vb.sequence = camsv->sequence++;
		done_buf->vb.field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(&done_buf->vb.vb2_buf, 0,
				      camsv->fmt.sizeimage);
		vb2_buffer_done(&done_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}

	return IRQ_HANDLED;
}

static void mtk_camsv_return_all_buffers(struct mtk_camsv *camsv,
					 enum vb2_buffer_state state)
{
	struct mtk_camsv_buffer *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&camsv->buf_lock, flags);

	if (camsv->curr_buf) {
		vb2_buffer_done(&camsv->curr_buf->vb.vb2_buf, state);
		camsv->curr_buf = NULL;
	}
	if (camsv->next_buf) {
		vb2_buffer_done(&camsv->next_buf->vb.vb2_buf, state);
		camsv->next_buf = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &camsv->pending_bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}

	spin_unlock_irqrestore(&camsv->buf_lock, flags);
}

/* VB2 queue operations */
static int mtk_camsv_queue_setup(struct vb2_queue *q,
				 unsigned int *num_buffers,
				 unsigned int *num_planes,
				 unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);
	unsigned int size = camsv->fmt.sizeimage;

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < size)
			return -EINVAL;
		return 0;
	}

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int mtk_camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mtk_camsv_buffer *buf = to_camsv_buf(vbuf);

	if (vb2_plane_size(vb, 0) < camsv->fmt.sizeimage)
		return -EINVAL;

	buf->dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	vb2_set_plane_payload(vb, 0, camsv->fmt.sizeimage);
	return 0;
}

static void mtk_camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mtk_camsv_buffer *buf = to_camsv_buf(vbuf);
	unsigned long flags;

	spin_lock_irqsave(&camsv->buf_lock, flags);
	if (camsv->streaming && !camsv->next_buf) {
		camsv->next_buf = buf;
		mtk_camsv_program_buf(camsv, buf);
	} else {
		list_add_tail(&buf->list, &camsv->pending_bufs);
	}
	spin_unlock_irqrestore(&camsv->buf_lock, flags);
}

static int mtk_camsv_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);
	struct mtk_seninf_port *port = camsv->port;
	unsigned long flags;
	int ret;

	if (!port) {
		ret = -ENODEV;
		goto err_return;
	}

	ret = video_device_pipeline_alloc_start(&camsv->vdev);
	if (ret)
		goto err_return;

	ret = pm_runtime_resume_and_get(camsv->dev);
	if (ret < 0)
		goto err_pipeline;

	camsv->sequence = 0;
	camsv->irq_sof_cnt = 0;
	camsv->irq_done_cnt = 0;
	camsv->irq_err_cnt = 0;
	/* Use 2-pixel mode (1) for high-res sensors, 1-pixel mode (0) otherwise */
	camsv->pix_mode = (camsv->fmt.width > 2048) ? 1 : 0;

	mtk_camsv_hw_config(camsv);

	spin_lock_irqsave(&camsv->buf_lock, flags);
	camsv->curr_buf = NULL;
	camsv->next_buf = NULL;
	if (!list_empty(&camsv->pending_bufs)) {
		camsv->next_buf = list_first_entry(&camsv->pending_bufs,
						   struct mtk_camsv_buffer,
						   list);
		list_del(&camsv->next_buf->list);
		mtk_camsv_program_buf(camsv, camsv->next_buf);
	}
	camsv->streaming = true;
	spin_unlock_irqrestore(&camsv->buf_lock, flags);

	mtk_camsv_latch_and_enable(camsv);

	ret = mtk_seninf_port_stream(port, true, camsv->fmt.width,
				     camsv->fmt.height, camsv->active_fmt,
				     camsv->pix_mode);
	if (ret)
		goto err_hw;

	return 0;

err_hw:
	spin_lock_irqsave(&camsv->buf_lock, flags);
	camsv->streaming = false;
	spin_unlock_irqrestore(&camsv->buf_lock, flags);
	mtk_camsv_hw_stop(camsv);
	pm_runtime_put_sync(camsv->dev);
err_pipeline:
	video_device_pipeline_stop(&camsv->vdev);
err_return:
	mtk_camsv_return_all_buffers(camsv, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_camsv_stop_streaming(struct vb2_queue *q)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(q);
	struct mtk_seninf_port *port = camsv->port;
	unsigned long flags;

	if (camsv->irq_done_cnt == 0 && port) {
		mtk_seninf_dump_port_status(port);
		dev_info(camsv->dev,
			 "CAMSV stop stats: sof=%u done=%u err=%u frmsize=0x%08x inter=0x%08x fbc2=0x%08x\n",
			 camsv->irq_sof_cnt, camsv->irq_done_cnt,
			 camsv->irq_err_cnt,
			 readl(camsv->base + CAMSV_TG_FRMSIZE_ST),
			 readl(camsv->base + CAMSV_TG_INTER_ST),
			 readl(camsv->base + CAMSV_FBC_IMGO_CTL2));
	}

	if (port)
		mtk_seninf_port_stream(port, false, 0, 0, NULL, 0);

	spin_lock_irqsave(&camsv->buf_lock, flags);
	camsv->streaming = false;
	spin_unlock_irqrestore(&camsv->buf_lock, flags);

	mtk_camsv_hw_stop(camsv);
	synchronize_irq(camsv->irq);

	mtk_camsv_return_all_buffers(camsv, VB2_BUF_STATE_ERROR);
	pm_runtime_put_sync(camsv->dev);
	video_device_pipeline_stop(&camsv->vdev);
}

static const struct vb2_ops mtk_camsv_vb2_ops = {
	.queue_setup = mtk_camsv_queue_setup,
	.buf_prepare = mtk_camsv_buf_prepare,
	.buf_queue = mtk_camsv_buf_queue,
	.start_streaming = mtk_camsv_start_streaming,
	.stop_streaming = mtk_camsv_stop_streaming,
};

/* V4L2 ioctl operations */
static void mtk_camsv_fill_pix_fmt(struct v4l2_pix_format *pix,
				   const struct mtk_camsys_fmt *cfmt)
{
	u32 min_bpl, max_bpl;

	pix->width = clamp_t(u32, pix->width & ~1U,
			     MTK_CAMSYS_MIN_WIDTH, MTK_CAMSYS_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height & ~1U,
			      MTK_CAMSYS_MIN_HEIGHT, MTK_CAMSYS_MAX_HEIGHT);
	pix->pixelformat = cfmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	min_bpl = ALIGN(pix->width * cfmt->bpp, 16);
	max_bpl = min_t(u32, ALIGN(min_bpl + 256, 16), 0xfff0U);
	pix->bytesperline = clamp_t(u32, ALIGN(pix->bytesperline, 16),
				    min_bpl, max_bpl);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = (cfmt->fmt_sel == CAMSV_FMT_YUV422) ?
			  V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int mtk_camsv_querycap(struct file *file, void *fh,
			      struct v4l2_capability *cap)
{
	struct mtk_camsv *camsv = video_drvdata(file);

	strscpy(cap->driver, MTK_SENINF_DRIVER_NAME, sizeof(cap->driver));
	snprintf(cap->card, sizeof(cap->card), "MT6789 CAMSV%u",
		 camsv->cam_mux_id);
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(camsv->dev));
	return 0;
}

static int mtk_camsv_enum_fmt(struct file *file, void *fh,
			      struct v4l2_fmtdesc *f)
{
	unsigned int i, match = 0;

	for (i = 0; i < mtk_camsys_num_formats; i++) {
		if (f->mbus_code &&
		    mtk_camsys_formats[i].mbus_code != f->mbus_code)
			continue;
		if (match == f->index) {
			f->pixelformat = mtk_camsys_formats[i].fourcc;
			return 0;
		}
		match++;
	}

	return -EINVAL;
}

static int mtk_camsv_enum_framesizes(struct file *file, void *fh,
				     struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index > 0 || !mtk_camsys_find_fmt_by_fourcc(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_CAMSYS_MIN_WIDTH;
	fsize->stepwise.max_width = MTK_CAMSYS_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MTK_CAMSYS_MIN_HEIGHT;
	fsize->stepwise.max_height = MTK_CAMSYS_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int mtk_camsv_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);

	f->fmt.pix = camsv->fmt;
	return 0;
}

static int mtk_camsv_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	const struct mtk_camsys_fmt *cfmt;

	cfmt = mtk_camsys_find_fmt_by_fourcc(f->fmt.pix.pixelformat);
	if (!cfmt)
		cfmt = &mtk_camsys_formats[0];

	mtk_camsv_fill_pix_fmt(&f->fmt.pix, cfmt);
	return 0;
}

static int mtk_camsv_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);
	const struct mtk_camsys_fmt *cfmt;

	if (vb2_is_busy(&camsv->vb2_q))
		return -EBUSY;

	cfmt = mtk_camsys_find_fmt_by_fourcc(f->fmt.pix.pixelformat);
	if (!cfmt)
		cfmt = &mtk_camsys_formats[0];

	mtk_camsv_fill_pix_fmt(&f->fmt.pix, cfmt);
	camsv->fmt = f->fmt.pix;
	camsv->active_fmt = cfmt;
	return 0;
}

static const struct v4l2_ioctl_ops mtk_camsv_ioctl_ops = {
	.vidioc_querycap = mtk_camsv_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_camsv_enum_fmt,
	.vidioc_enum_framesizes = mtk_camsv_enum_framesizes,
	.vidioc_g_fmt_vid_cap = mtk_camsv_g_fmt,
	.vidioc_try_fmt_vid_cap = mtk_camsv_try_fmt,
	.vidioc_s_fmt_vid_cap = mtk_camsv_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_camsv_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int mtk_camsv_link_validate(struct media_link *link)
{
	struct video_device *vdev = media_entity_to_video_device(link->sink->entity);
	struct mtk_camsv *camsv = video_get_drvdata(vdev);
	struct v4l2_subdev *sd = media_entity_to_v4l2_subdev(link->source->entity);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.pad = link->source->index,
	};
	int ret;

	/* Allow test pattern capture directly from video node */
	if (camsv->port &&
	    (camsv->port->test_pattern || mtk_seninf_force_test_pattern()))
		return 0;

	ret = v4l2_subdev_call_state_active(sd, pad, get_fmt, &fmt);
	if (ret)
		return ret;

	if (fmt.format.width != camsv->fmt.width ||
	    fmt.format.height != camsv->fmt.height) {
		dev_err(camsv->dev,
			"pipeline size mismatch: subdev=%ux%u video=%ux%u\n",
			fmt.format.width, fmt.format.height,
			camsv->fmt.width, camsv->fmt.height);
		return -EPIPE;
	}

	if (fmt.format.code != camsv->active_fmt->mbus_code) {
		dev_err(camsv->dev,
			"pipeline mbus mismatch: subdev=0x%04x video=0x%04x\n",
			fmt.format.code, camsv->active_fmt->mbus_code);
		return -EPIPE;
	}

	return 0;
}

static const struct media_entity_operations mtk_camsv_entity_ops = {
	.link_validate = mtk_camsv_link_validate,
};

static int mtk_camsv_bind(struct device *dev, struct device *master, void *data)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);
	struct mtk_seninf *seninf = data;
	struct vb2_queue *q = &camsv->vb2_q;
	struct video_device *vdev = &camsv->vdev;
	int ret;

	ret = mtk_seninf_register_camsv(seninf, camsv);
	if (ret)
		return ret;

	camsv->active_fmt = &mtk_camsys_formats[0];
	camsv->fmt.width = MTK_CAMSYS_DEF_WIDTH;
	camsv->fmt.height = MTK_CAMSYS_DEF_HEIGHT;
	mtk_camsv_fill_pix_fmt(&camsv->fmt, camsv->active_fmt);

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF | VB2_READ;
	q->drv_priv = camsv;
	q->ops = &mtk_camsv_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_camsv_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 1;
	q->lock = &camsv->vlock;
	q->dev = camsv->dev;

	ret = vb2_queue_init(q);
	if (ret)
		goto err_unreg;

	camsv->pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	vdev->entity.ops = &mtk_camsv_entity_ops;
	ret = media_entity_pads_init(&vdev->entity, 1, &camsv->pad);
	if (ret)
		goto err_vb2;

	snprintf(vdev->name, sizeof(vdev->name), "mtk-camsv%u",
		 camsv->cam_mux_id);
	vdev->release = video_device_release_empty;
	vdev->fops = &mtk_camsv_fops;
	vdev->ioctl_ops = &mtk_camsv_ioctl_ops;
	vdev->v4l2_dev = &seninf->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &camsv->vlock;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, camsv);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_entity;

	return 0;

err_entity:
	media_entity_cleanup(&vdev->entity);
err_vb2:
	vb2_queue_release(q);
err_unreg:
	mtk_seninf_unregister_camsv(seninf, camsv);
	return ret;
}

static void mtk_camsv_unbind(struct device *dev, struct device *master, void *data)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);
	struct mtk_seninf *seninf = data;

	video_unregister_device(&camsv->vdev);
	media_entity_cleanup(&camsv->vdev.entity);
	vb2_queue_release(&camsv->vb2_q);
	mtk_seninf_unregister_camsv(seninf, camsv);
}

static const struct component_ops mtk_camsv_component_ops = {
	.bind = mtk_camsv_bind,
	.unbind = mtk_camsv_unbind,
};

static int mtk_camsv_runtime_resume(struct device *dev)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(camsv->num_clks, camsv->clks);
}

static int mtk_camsv_runtime_suspend(struct device *dev)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(camsv->num_clks, camsv->clks);
	return 0;
}

static const struct dev_pm_ops mtk_camsv_pm_ops = {
	RUNTIME_PM_OPS(mtk_camsv_runtime_suspend,
		       mtk_camsv_runtime_resume, NULL)
};

static int mtk_camsv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_camsv *camsv;
	int ret;

	camsv = devm_kzalloc(dev, sizeof(*camsv), GFP_KERNEL);
	if (!camsv)
		return -ENOMEM;

	camsv->dev = dev;
	mutex_init(&camsv->vlock);
	spin_lock_init(&camsv->buf_lock);
	INIT_LIST_HEAD(&camsv->pending_bufs);
	platform_set_drvdata(pdev, camsv);

	camsv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(camsv->base))
		return dev_err_probe(dev, PTR_ERR(camsv->base),
				     "failed to map camsv registers\n");

	camsv->irq = platform_get_irq(pdev, 0);
	if (camsv->irq < 0)
		return camsv->irq;

	ret = of_property_read_u32(dev->of_node, "mediatek,cam-mux-id",
				   &camsv->cam_mux_id);
	if (ret)
		return dev_err_probe(dev, ret, "missing mediatek,cam-mux-id\n");

	camsv->num_clks = devm_clk_bulk_get_all(dev, &camsv->clks);
	if (camsv->num_clks < 0)
		return dev_err_probe(dev, camsv->num_clks,
				     "failed to get camsv clocks\n");

	/*
	 * MT6789 CAM/MDP IOMMU Region 2 maps 8G..12G (34-bit IOVA).
	 * Set 34-bit DMA mask so iommu-dma can allocate in Region 2.
	 */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 34-bit DMA mask\n");

	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	ret = devm_request_irq(dev, camsv->irq, mtk_camsv_irq, 0,
			       dev_name(dev), camsv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ %d\n",
				     camsv->irq);

	/* Keep CAM power domain off while idle */
	pm_runtime_enable(dev);

	ret = component_add(dev, &mtk_camsv_component_ops);
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	return 0;
}

static void mtk_camsv_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_camsv_component_ops);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_camsv_of_match[] = {
	{ .compatible = "mediatek,mt6789-camsv" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv_of_match);

struct platform_driver mtk_camsv_driver = {
	.probe = mtk_camsv_probe,
	.remove = mtk_camsv_remove,
	.driver = {
		.name = "mtk-camsv",
		.of_match_table = mtk_camsv_of_match,
		.pm = pm_ptr(&mtk_camsv_pm_ops),
	},
};
