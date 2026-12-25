// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) V4L2 M2M stateful hardware video encoder driver.
 *
 * Exposes strictly the video encoder codecs natively supported by MT6789
 * VENC silicon: H.264/AVC (V4L2_PIX_FMT_H264) and H.265/HEVC
 * (V4L2_PIX_FMT_HEVC).
 */

#include <linux/clk.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mt6789_venc.h"
#include "mt6789_venc_regs.h"

/* Only MT6789 silicon-supported output & capture formats */
static const struct mt6789_venc_fmt mt6789_venc_fmts[] = {
	/* Raw input formats (OUTPUT queue) */
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 1,
		.scan_type = VENC_SCAN_NV12,
		.is_contiguous = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12M,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 2,
		.scan_type = VENC_SCAN_NV12,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 1,
		.scan_type = VENC_SCAN_NV21,
		.is_contiguous = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV21M,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 2,
		.scan_type = VENC_SCAN_NV21,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 1,
		.scan_type = VENC_SCAN_I420,
		.is_3plane_yuv = true,
		.is_contiguous = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_YUV420M,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 3,
		.scan_type = VENC_SCAN_I420,
		.is_3plane_yuv = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_YVU420,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 1,
		.scan_type = VENC_SCAN_I420,
		.swap_uv = true,
		.is_3plane_yuv = true,
		.is_contiguous = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_YVU420M,
		.type = MT6789_FMT_OUTPUT,
		.num_planes = 3,
		.scan_type = VENC_SCAN_I420,
		.swap_uv = true,
		.is_3plane_yuv = true,
	},
	/* Hardware-encoded bitstream formats (CAPTURE queue) */
	{
		.fourcc = V4L2_PIX_FMT_H264,
		.type = MT6789_FMT_CAPTURE,
		.num_planes = 1,
	},
	{
		.fourcc = V4L2_PIX_FMT_HEVC,
		.type = MT6789_FMT_CAPTURE,
		.num_planes = 1,
	},
};

static inline struct mt6789_venc_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct mt6789_venc_ctx, fh);
}

static inline struct mt6789_venc_ctx *file_to_ctx(struct file *file)
{
	return fh_to_ctx(file_to_v4l2_fh(file));
}

static inline struct mt6789_venc_ctx *ctrl_to_ctx(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct mt6789_venc_ctx, ctrl_handler);
}

static const struct mt6789_venc_fmt *
mt6789_venc_find_fmt(u32 fourcc, enum mt6789_venc_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_venc_fmts); i++) {
		if (mt6789_venc_fmts[i].type == type &&
		    mt6789_venc_fmts[i].fourcc == fourcc)
			return &mt6789_venc_fmts[i];
	}
	return NULL;
}

static const struct mt6789_venc_fmt *
mt6789_venc_default_fmt(enum mt6789_venc_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_venc_fmts); i++) {
		if (mt6789_venc_fmts[i].type == type)
			return &mt6789_venc_fmts[i];
	}
	return &mt6789_venc_fmts[0];
}

/* ---- Shared HW & DMA helpers ---- */

void mt6789_venc_hw_reset(struct mt6789_venc_dev *dev)
{
	venc_write(dev, VENC_SW_RESET, 0);
	(void)venc_read(dev, VENC_SW_RESET);
	venc_write(dev, VENC_SW_RESET, 1);
	(void)venc_read(dev, VENC_SW_RESET);
}

void mt6789_venc_hw_dump_debug(struct mt6789_venc_dev *dev, const char *tag,
			       const struct mt6789_venc_frame_in *in,
			       const struct mt6789_venc_bs_out *out)
{
	dev_err(dev->dev,
		"%s dbg: 00=0x%x 04=0x%x 08=0x%x 10=0x%x 24=0x%x 28=0x%x 2c=0x%x 30=0x%x\n",
		tag,
		venc_read(dev, VENC_HW_MODE_SEL),
		venc_read(dev, VENC_ENC_CFG0),
		venc_read(dev, VENC_ENC_CFG1),
		venc_read(dev, VENC_PIC_CTRL),
		venc_read(dev, VENC_PIC_MB_SIZE),
		venc_read(dev, VENC_SRC_CFG),
		venc_read(dev, VENC_PIC_MB_NUM),
		venc_read(dev, VENC_PROFILE_LEVEL));
	dev_err(dev->dev,
		"%s dbg: 48=0x%x 4c=0x%x 58=0x%x 5c=0x%x 98=0x%x a4=0x%x ec=0x%x mbcnt=0x%x mbxy=0x%x\n",
		tag,
		venc_read(dev, VENC_RC_BITRATE),
		venc_read(dev, VENC_RC_FPS_MODE),
		venc_read(dev, VENC_TRIGGER),
		venc_read(dev, VENC_IRQ_STATUS),
		venc_read(dev, VENC_BS_BYTE_CNT),
		venc_read(dev, VENC_IRQ_ENABLE),
		venc_read(dev, VENC_CLOCK_GATE),
		venc_read(dev, VENC_DBG_MB_CNT),
		venc_read(dev, VENC_DBG_MB_XY));
	dev_err(dev->dev,
		"%s dbg: bs=0x%x(sz=0x%x) y=0x%x u=0x%x v=0x%x rec=0x%x/%x mv=0x%x/%x rcpu=0x%x/%x frrc=0x%x 130=0x%x 1030=0x%x\n",
		tag,
		venc_read(dev, VENC_BS_ADDR),
		venc_read(dev, VENC_BS_SIZE),
		venc_read(dev, VENC_SRC_Y_ADDR),
		venc_read(dev, VENC_SRC_U_ADDR),
		venc_read(dev, VENC_SRC_V_ADDR),
		venc_read(dev, VENC_REC_LUMA_ADDR),
		venc_read(dev, VENC_REC_CHROMA_ADDR),
		venc_read(dev, VENC_MV1_ADDR),
		venc_read(dev, VENC_MV2_ADDR),
		venc_read(dev, VENC_RCPU_CODE_ADDR),
		venc_read(dev, VENC_RCPU_INFO_ADDR),
		venc_read(dev, VENC_FRRC_INFO_ADDR),
		venc_read(dev, VENC_H264_GCE_IRQ_CFG),
		venc_read(dev, VENC_GCE_CTRL));
	if (in && out)
		dev_err(dev->dev,
			"%s dma: y=%pad u=%pad v=%pad bs=%pad(sz=%zu)\n",
			tag, &in->y_dma, &in->u_dma, &in->v_dma,
			&out->dma, out->size);
}

static irqreturn_t mt6789_venc_irq_handler(int irq, void *priv)
{
	struct mt6789_venc_dev *dev = priv;
	u32 status;
	unsigned long flags;

	status = venc_read(dev, VENC_IRQ_STATUS);
	if (!status)
		return IRQ_NONE;

	venc_write(dev, VENC_IRQ_ACK, status);

	spin_lock_irqsave(&dev->irq_lock, flags);
	dev->irq_status |= status;
	if (dev->irq_wait_mask && (dev->irq_status & dev->irq_wait_mask))
		complete(&dev->irq_done);
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	return IRQ_HANDLED;
}

int mt6789_venc_hw_trigger_wait(struct mt6789_venc_dev *dev, u32 irq_en,
				u32 hw_mode_sel, u32 trig, u32 wait_mask,
				u32 *status_out)
{
	unsigned long flags, rem;

	spin_lock_irqsave(&dev->irq_lock, flags);
	dev->irq_status = 0;
	dev->irq_wait_mask = wait_mask;
	reinit_completion(&dev->irq_done);
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	/* Clear any stale IRQ bits before enabling & triggering */
	{
		u32 stale = venc_read(dev, VENC_IRQ_STATUS);

		if (stale)
			venc_write(dev, VENC_IRQ_ACK, stale);
	}
	venc_write(dev, VENC_IRQ_ENABLE, irq_en);
	venc_write(dev, VENC_HW_MODE_SEL, hw_mode_sel);
	venc_write(dev, VENC_GCE_CTRL, 0);
	venc_write(dev, VENC_CLOCK_GATE, 1);
	venc_write(dev, VENC_TRIGGER, trig);

	rem = wait_for_completion_timeout(&dev->irq_done,
					  msecs_to_jiffies(MT6789_VENC_IRQ_TIMEOUT_MS));

	spin_lock_irqsave(&dev->irq_lock, flags);
	*status_out = dev->irq_status;
	dev->irq_wait_mask = 0;
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	if (!rem) {
		u32 raw = venc_read(dev, VENC_IRQ_STATUS);

		if (raw)
			venc_write(dev, VENC_IRQ_ACK, raw);
		*status_out |= raw;
		return -ETIMEDOUT;
	}

	return 0;
}

int mt6789_venc_alloc_dma(struct mt6789_venc_dev *dev,
			  struct mt6789_venc_dma_buf *buf, size_t size)
{
	size_t aligned = PAGE_ALIGN(size);

	buf->va = dma_alloc_coherent(dev->dev, aligned, &buf->dma, GFP_KERNEL);
	if (!buf->va)
		return -ENOMEM;

	memset(buf->va, 0, aligned);
	buf->size = aligned;
	return 0;
}

void mt6789_venc_free_dma(struct mt6789_venc_dev *dev,
			  struct mt6789_venc_dma_buf *buf)
{
	if (!buf->va)
		return;

	dma_free_coherent(dev->dev, buf->size, buf->va, buf->dma);
	buf->va = NULL;
	buf->dma = 0;
	buf->size = 0;
}

int mt6789_venc_load_rcpu_fw(struct mt6789_venc_ctx *ctx, const char *fw_name)
{
	struct mt6789_venc_dev *dev = ctx->dev;
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, fw_name, dev->dev);
	if (ret) {
		dev_err(dev->dev, "failed to load RCPU firmware %s: %d\n",
			fw_name, ret);
		return ret;
	}

	if (fw->size != MT6789_VENC_RCPU_CODE_SIZE) {
		dev_err(dev->dev, "unexpected RCPU firmware %s size %zu (expected %u)\n",
			fw_name, fw->size, MT6789_VENC_RCPU_CODE_SIZE);
		release_firmware(fw);
		return -EINVAL;
	}

	ret = mt6789_venc_alloc_dma(dev, &ctx->rcpu_code,
				    MT6789_VENC_RCPU_CODE_SIZE);
	if (ret) {
		release_firmware(fw);
		return ret;
	}

	memcpy(ctx->rcpu_code.va, fw->data, fw->size);
	release_firmware(fw);
	return 0;
}

u32 mt6789_venc_get_fps(const struct mt6789_venc_ctx *ctx)
{
	u32 num = ctx->params.fps_num;
	u32 den = ctx->params.fps_den;

	if (!num || !den)
		return 30;
	return clamp_t(u32, DIV_ROUND_CLOSEST(num, den), 1, 120);
}

u32 mt6789_venc_calc_uv_pitch_mb(const struct mt6789_venc_ctx *ctx)
{
	u32 y_stride = ctx->out_pix.plane_fmt[0].bytesperline;

	if (!ctx->out_fmt->is_3plane_yuv)
		return y_stride >> 4;

	if (ctx->out_fmt->num_planes == 3) {
		u32 uv_stride = ctx->out_pix.plane_fmt[1].bytesperline;

		return (ALIGN(uv_stride, 16) >> 3) & ~1U;
	}

	return (ALIGN(y_stride >> 1, 16) >> 3) & ~1U;
}

/* ---- Format calculation helpers ---- */

static void mt6789_venc_fill_out_pix(struct v4l2_pix_format_mplane *pix,
				     const struct mt6789_venc_fmt *fmt)
{
	u32 w = clamp_t(u32, ALIGN(pix->width, 2),
			MT6789_VENC_MIN_W, MT6789_VENC_MAX_W);
	u32 h = clamp_t(u32, ALIGN(pix->height, 2),
			MT6789_VENC_MIN_H, MT6789_VENC_MAX_H);
	u32 stride_align = fmt->is_3plane_yuv ? 32U : 16U;
	u32 req_stride = pix->plane_fmt[0].bytesperline;
	u32 y_stride;

	if (req_stride < w || req_stride > ALIGN(MT6789_VENC_MAX_W, 32U))
		req_stride = w;
	y_stride = ALIGN(req_stride, stride_align);

	pix->width = w;
	pix->height = h;
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = fmt->num_planes;
	pix->flags = 0;

	if (!pix->colorspace) {
		pix->colorspace = V4L2_COLORSPACE_REC709;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	}

	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));

	if (fmt->num_planes == 1) {
		pix->plane_fmt[0].bytesperline = y_stride;
		pix->plane_fmt[0].sizeimage = y_stride * h * 3 / 2;
	} else if (fmt->num_planes == 2) {
		pix->plane_fmt[0].bytesperline = y_stride;
		pix->plane_fmt[0].sizeimage = y_stride * h;
		pix->plane_fmt[1].bytesperline = y_stride;
		pix->plane_fmt[1].sizeimage = y_stride * (h / 2);
	} else {
		u32 uv_stride = ALIGN(y_stride >> 1, 16);

		pix->plane_fmt[0].bytesperline = y_stride;
		pix->plane_fmt[0].sizeimage = y_stride * h;
		pix->plane_fmt[1].bytesperline = uv_stride;
		pix->plane_fmt[1].sizeimage = uv_stride * (h / 2);
		pix->plane_fmt[2].bytesperline = uv_stride;
		pix->plane_fmt[2].sizeimage = uv_stride * (h / 2);
	}
}

static void mt6789_venc_fill_cap_pix(struct v4l2_pix_format_mplane *pix,
				     const struct mt6789_venc_fmt *fmt,
				     u32 w, u32 h)
{
	u32 req_sz = pix->plane_fmt[0].sizeimage;
	u32 sz = req_sz ? PAGE_ALIGN(req_sz) : SZ_2M;

	pix->width = w;
	pix->height = h;
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->flags = 0;

	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = 0;
	pix->plane_fmt[0].sizeimage = clamp_t(u32, sz, SZ_256K, SZ_8M);
}

/* ---- Stream resource management ---- */

static int mt6789_venc_ensure_stream_init(struct mt6789_venc_ctx *ctx)
{
	if (ctx->bufs_allocated)
		return 0;

	ctx->hdr_ready = false;
	ctx->hdr_sent = false;
	ctx->frame_idx = 0;
	ctx->gop_cnt = 0;
	ctx->last_idr_idx = 0;
	ctx->idr_id = 0;

	if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_HEVC)
		return mt6789_venc_hevc_init_stream(ctx);
	return mt6789_venc_h264_init_stream(ctx);
}

static void mt6789_venc_deinit_stream(struct mt6789_venc_ctx *ctx)
{
	if (!ctx->bufs_allocated)
		return;

	if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_HEVC)
		mt6789_venc_hevc_deinit_stream(ctx);
	else
		mt6789_venc_h264_deinit_stream(ctx);

	ctx->hdr_ready = false;
	ctx->hdr_sent = false;
	if (ctx->dev->last_ctx == ctx)
		ctx->dev->last_ctx = NULL;
}

static void mt6789_venc_send_eos_event(struct mt6789_venc_ctx *ctx)
{
	static const struct v4l2_event eos_ev = {
		.type = V4L2_EVENT_EOS,
	};

	if (!ctx->eos_sent) {
		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		ctx->eos_sent = true;
	}
}

/* ---- M2M encode worker ---- */

static void mt6789_venc_extract_in_addrs(struct mt6789_venc_ctx *ctx,
					 struct vb2_v4l2_buffer *src_buf,
					 struct mt6789_venc_frame_in *in)
{
	const struct mt6789_venc_fmt *fmt = ctx->out_fmt;
	u32 y_stride = ctx->out_pix.plane_fmt[0].bytesperline;
	u32 h = ctx->out_pix.height;
	dma_addr_t p0, p1 = 0, p2 = 0;

	p0 = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0) +
	     src_buf->vb2_buf.planes[0].data_offset;

	if (fmt->num_planes == 1) {
		/* Contiguous single-plane NV12/NV21/YUV420/YVU420 */
		size_t y_size = (size_t)y_stride * h;

		if (fmt->is_3plane_yuv) {
			u32 uv_stride = y_stride >> 1;
			size_t c_size = (size_t)uv_stride * (h >> 1);

			p1 = p0 + y_size;
			p2 = p1 + c_size;
		} else {
			p1 = p0 + y_size;
			p2 = 0;
		}
	} else if (fmt->num_planes == 2) {
		p1 = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 1) +
		     src_buf->vb2_buf.planes[1].data_offset;
		p2 = 0;
	} else {
		p1 = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 1) +
		     src_buf->vb2_buf.planes[1].data_offset;
		p2 = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 2) +
		     src_buf->vb2_buf.planes[2].data_offset;
	}

	in->y_dma = p0;
	if (fmt->swap_uv) {
		/* VENC_SRC_U_ADDR expects U, VENC_SRC_V_ADDR expects V */
		in->u_dma = p2;
		in->v_dma = p1;
	} else {
		in->u_dma = p1;
		in->v_dma = p2;
	}
}

static void mt6789_venc_encode_work(struct work_struct *work)
{
	struct mt6789_venc_ctx *ctx =
		container_of(work, struct mt6789_venc_ctx, encode_work);
	struct mt6789_venc_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_buf = NULL, *dst_buf = NULL;
	struct mt6789_venc_frame_in in = {};
	struct mt6789_venc_bs_out out = {};
	bool separate_hdr;
	bool prepend_hdr;
	bool last_frame = false;
	int ret = 0;

	mutex_lock(&dev->hw_mutex);
	ret = pm_runtime_resume_and_get(dev->dev);
	if (ret < 0) {
		dev_err(dev->dev, "pm_runtime_resume_and_get failed: %d\n", ret);
		mutex_unlock(&dev->hw_mutex);
		v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	/* Handle drain completion when OUTPUT queue is already empty */
	if (READ_ONCE(ctx->draining) &&
	    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) == 0) {
		dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (dst_buf) {
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
			dst_buf->sequence = ctx->cap_seq++;
			dst_buf->flags = V4L2_BUF_FLAG_LAST;
			v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, dst_buf);
			mt6789_venc_send_eos_event(ctx);
			WRITE_ONCE(ctx->draining, false);
		}
		goto out_pm;
	}

	separate_hdr = (ctx->params.header_mode ==
			V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE);

	/* Emit standalone header buffer first when HEADER_MODE_SEPARATE */
	if (separate_hdr && !ctx->hdr_sent) {
		dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!dst_buf)
			goto out_pm;

		if (!ctx->hdr_ready) {
			if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_HEVC)
				ret = mt6789_venc_hevc_build_headers(ctx);
			else
				ret = mt6789_venc_h264_build_headers(ctx);
		}

		if (!ret && ctx->hdr_len <= vb2_plane_size(&dst_buf->vb2_buf, 0)) {
			void *va = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);

			if (va)
				memcpy(va, ctx->hdr_data, ctx->hdr_len);
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, ctx->hdr_len);
			dst_buf->sequence = ctx->cap_seq++;
			dst_buf->flags = V4L2_BUF_FLAG_KEYFRAME;
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_DONE);
			ctx->hdr_sent = true;
		} else {
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
		}
		goto out_pm;
	}

	if (!v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx) ||
	    !v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx))
		goto out_pm;

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src_buf || !dst_buf) {
		if (src_buf)
			v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		if (dst_buf)
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
		goto out_pm;
	}

	if (READ_ONCE(ctx->draining) &&
	    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) == 0)
		last_frame = true;

	mt6789_venc_extract_in_addrs(ctx, src_buf, &in);
	out.va = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);
	out.dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	out.size = vb2_plane_size(&dst_buf->vb2_buf, 0);

	prepend_hdr = (!separate_hdr && ctx->frame_idx == 0) ||
		      ctx->params.prepend_spspps;

	if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_HEVC)
		ret = mt6789_venc_hevc_encode_frame(ctx, &in, &out, prepend_hdr);
	else
		ret = mt6789_venc_h264_encode_frame(ctx, &in, &out, prepend_hdr);

	/* Re-check drain if V4L2_ENC_CMD_STOP arrived while HW was running */
	if (!last_frame && READ_ONCE(ctx->draining) &&
	    v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) == 0)
		last_frame = true;

	src_buf->sequence = ctx->out_seq++;
	v4l2_m2m_buf_copy_metadata(src_buf, dst_buf);
	dst_buf->sequence = ctx->cap_seq++;
	dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			    V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);

	if (ret) {
		vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
		if (last_frame) {
			dst_buf->flags |= V4L2_BUF_FLAG_LAST;
			WRITE_ONCE(ctx->draining, false);
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
			mt6789_venc_send_eos_event(ctx);
		} else {
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
		}
	} else {
		vb2_set_plane_payload(&dst_buf->vb2_buf, 0, out.bytesused);
		dst_buf->flags |= out.is_keyframe ? V4L2_BUF_FLAG_KEYFRAME :
						    V4L2_BUF_FLAG_PFRAME;
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_DONE);
		if (last_frame) {
			WRITE_ONCE(ctx->draining, false);
			v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, dst_buf);
			mt6789_venc_send_eos_event(ctx);
		} else {
			v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_DONE);
		}
	}

out_pm:
	pm_runtime_mark_last_busy(dev->dev);
	pm_runtime_put_autosuspend(dev->dev);
	mutex_unlock(&dev->hw_mutex);

	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

static int mt6789_venc_job_ready(void *priv)
{
	struct mt6789_venc_ctx *ctx = priv;
	u32 src_n = v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx);
	u32 dst_n = v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx);

	if (!ctx->bufs_allocated || dst_n == 0)
		return 0;

	if (ctx->params.header_mode == V4L2_MPEG_VIDEO_HEADER_MODE_SEPARATE &&
	    !ctx->hdr_sent)
		return 1;

	if (src_n > 0)
		return 1;

	if (READ_ONCE(ctx->draining))
		return 1;

	return 0;
}

static void mt6789_venc_device_run(void *priv)
{
	struct mt6789_venc_ctx *ctx = priv;

	queue_work(ctx->dev->encode_wq, &ctx->encode_work);
}

static void mt6789_venc_job_abort(void *priv)
{
	struct mt6789_venc_ctx *ctx = priv;

	flush_work(&ctx->encode_work);
}

static const struct v4l2_m2m_ops mt6789_venc_m2m_ops = {
	.device_run = mt6789_venc_device_run,
	.job_ready = mt6789_venc_job_ready,
	.job_abort = mt6789_venc_job_abort,
};

/* ---- VB2 queue ops ---- */

static int mt6789_venc_queue_setup(struct vb2_queue *q,
				   unsigned int *num_buffers,
				   unsigned int *num_planes,
				   unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mt6789_venc_ctx *ctx = vb2_get_drv_priv(q);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(q->type) ? &ctx->out_pix : &ctx->cap_pix;
	unsigned int i;

	if (*num_planes) {
		if (*num_planes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < *num_planes; i++) {
			u32 min_sz = V4L2_TYPE_IS_OUTPUT(q->type) ?
				     pix->plane_fmt[i].sizeimage : SZ_256K;

			if (sizes[i] < min_sz)
				return -EINVAL;
		}
		return 0;
	}

	*num_planes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;

	if (*num_buffers < 2)
		*num_buffers = 2;

	return 0;
}

static int mt6789_venc_buf_prepare(struct vb2_buffer *vb)
{
	struct mt6789_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		&ctx->out_pix : &ctx->cap_pix;
	unsigned int i;

	for (i = 0; i < pix->num_planes; i++) {
		u32 min_sz = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
			     pix->plane_fmt[i].sizeimage : SZ_256K;

		if (vb2_plane_size(vb, i) < min_sz) {
			dev_err(ctx->dev->dev,
				"plane %u too small (%lu < %u)\n",
				i, vb2_plane_size(vb, i), min_sz);
			return -EINVAL;
		}
	}
	return 0;
}

static void mt6789_venc_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mt6789_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int mt6789_venc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mt6789_venc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->out_seq = 0;
		WRITE_ONCE(ctx->draining, false);
		ctx->eos_sent = false;
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	} else {
		ctx->cap_seq = 0;
	}

	ret = mt6789_venc_ensure_stream_init(ctx);
	if (ret) {
		if (V4L2_TYPE_IS_OUTPUT(q->type)) {
			while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
				v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
		} else {
			while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
				v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
		}
		return ret;
	}

	return 0;
}

static void mt6789_venc_stop_streaming(struct vb2_queue *q)
{
	struct mt6789_venc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	flush_work(&ctx->encode_work);

	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		WRITE_ONCE(ctx->draining, false);
		ctx->eos_sent = false;
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	} else {
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) &&
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		mt6789_venc_deinit_stream(ctx);
}

static const struct vb2_ops mt6789_venc_vb2_ops = {
	.queue_setup = mt6789_venc_queue_setup,
	.buf_prepare = mt6789_venc_buf_prepare,
	.buf_queue = mt6789_venc_buf_queue,
	.start_streaming = mt6789_venc_start_streaming,
	.stop_streaming = mt6789_venc_stop_streaming,
};

/* ---- V4L2 IOCTLs ---- */

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, MT6789_VENC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6789 Hardware Video Encoder", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", MT6789_VENC_NAME);
	return 0;
}

static int vidioc_enum_fmt(struct v4l2_fmtdesc *f, enum mt6789_venc_fmt_type type)
{
	unsigned int i, idx = 0;

	for (i = 0; i < ARRAY_SIZE(mt6789_venc_fmts); i++) {
		if (mt6789_venc_fmts[i].type != type)
			continue;
		if (idx == f->index) {
			f->pixelformat = mt6789_venc_fmts[i].fourcc;
			return 0;
		}
		idx++;
	}
	return -EINVAL;
}

static int vidioc_enum_fmt_out(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(f, MT6789_FMT_OUTPUT);
}

static int vidioc_enum_fmt_cap(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	return vidioc_enum_fmt(f, MT6789_FMT_CAPTURE);
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!mt6789_venc_find_fmt(fsize->pixel_format, MT6789_FMT_OUTPUT) &&
	    !mt6789_venc_find_fmt(fsize->pixel_format, MT6789_FMT_CAPTURE))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MT6789_VENC_MIN_W;
	fsize->stepwise.max_width = MT6789_VENC_MAX_W;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MT6789_VENC_MIN_H;
	fsize->stepwise.max_height = MT6789_VENC_MAX_H;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int vidioc_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = ctx->out_pix;
	return 0;
}

static int vidioc_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = ctx->cap_pix;
	return 0;
}

static int vidioc_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct mt6789_venc_fmt *fmt;

	fmt = mt6789_venc_find_fmt(f->fmt.pix_mp.pixelformat, MT6789_FMT_OUTPUT);
	if (!fmt)
		fmt = mt6789_venc_default_fmt(MT6789_FMT_OUTPUT);

	mt6789_venc_fill_out_pix(&f->fmt.pix_mp, fmt);
	return 0;
}

static int vidioc_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);
	const struct mt6789_venc_fmt *fmt;

	fmt = mt6789_venc_find_fmt(f->fmt.pix_mp.pixelformat, MT6789_FMT_CAPTURE);
	if (!fmt)
		fmt = mt6789_venc_default_fmt(MT6789_FMT_CAPTURE);

	mt6789_venc_fill_cap_pix(&f->fmt.pix_mp, fmt,
				 ctx->crop.width, ctx->crop.height);
	f->fmt.pix_mp.colorspace = ctx->out_pix.colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->out_pix.ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->out_pix.quantization;
	f->fmt.pix_mp.xfer_func = ctx->out_pix.xfer_func;
	return 0;
}

static int vidioc_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
	const struct mt6789_venc_fmt *fmt;

	if (vb2_is_busy(vq))
		return -EBUSY;

	fmt = mt6789_venc_find_fmt(f->fmt.pix_mp.pixelformat, MT6789_FMT_OUTPUT);
	if (!fmt)
		fmt = mt6789_venc_default_fmt(MT6789_FMT_OUTPUT);

	mt6789_venc_fill_out_pix(&f->fmt.pix_mp, fmt);
	ctx->out_fmt = fmt;
	ctx->out_pix = f->fmt.pix_mp;
	ctx->crop.left = 0;
	ctx->crop.top = 0;
	ctx->crop.width = ctx->out_pix.width;
	ctx->crop.height = ctx->out_pix.height;

	/* Propagate dimensions & colorimetry to CAPTURE format */
	mt6789_venc_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt,
				 ctx->crop.width, ctx->crop.height);
	ctx->cap_pix.colorspace = ctx->out_pix.colorspace;
	ctx->cap_pix.ycbcr_enc = ctx->out_pix.ycbcr_enc;
	ctx->cap_pix.quantization = ctx->out_pix.quantization;
	ctx->cap_pix.xfer_func = ctx->out_pix.xfer_func;
	ctx->hdr_ready = false;

	return 0;
}

static int vidioc_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	const struct mt6789_venc_fmt *fmt;

	if (vb2_is_busy(vq))
		return -EBUSY;

	fmt = mt6789_venc_find_fmt(f->fmt.pix_mp.pixelformat, MT6789_FMT_CAPTURE);
	if (!fmt)
		fmt = mt6789_venc_default_fmt(MT6789_FMT_CAPTURE);

	mt6789_venc_fill_cap_pix(&f->fmt.pix_mp, fmt,
				 ctx->crop.width, ctx->crop.height);
	f->fmt.pix_mp.colorspace = ctx->out_pix.colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->out_pix.ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->out_pix.quantization;
	f->fmt.pix_mp.xfer_func = ctx->out_pix.xfer_func;

	ctx->cap_fmt = fmt;
	ctx->cap_pix = f->fmt.pix_mp;
	ctx->hdr_ready = false;

	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->out_pix.width;
		s->r.height = ctx->out_pix.height;
		return 0;
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_s_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	    s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp_t(u32, ALIGN(s->r.width, 2),
			     MT6789_VENC_MIN_W, ctx->out_pix.width);
	s->r.height = clamp_t(u32, ALIGN(s->r.height, 2),
			      MT6789_VENC_MIN_H, ctx->out_pix.height);
	ctx->crop = s->r;
	mt6789_venc_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt,
				 ctx->crop.width, ctx->crop.height);
	ctx->hdr_ready = false;
	return 0;
}

static int vidioc_g_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	memset(&parm->parm.output, 0, sizeof(parm->parm.output));
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe.numerator = ctx->params.fps_den;
	parm->parm.output.timeperframe.denominator = ctx->params.fps_num;
	return 0;
}

static int vidioc_s_parm(struct file *file, void *priv,
			 struct v4l2_streamparm *parm)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);
	u32 num = parm->parm.output.timeperframe.denominator;
	u32 den = parm->parm.output.timeperframe.numerator;

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	if (num && den) {
		ctx->params.fps_num = num;
		ctx->params.fps_den = den;
	} else {
		ctx->params.fps_num = 30;
		ctx->params.fps_den = 1;
	}

	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe.numerator = ctx->params.fps_den;
	parm->parm.output.timeperframe.denominator = ctx->params.fps_num;
	ctx->hdr_ready = false;
	return 0;
}

static int vidioc_try_encoder_cmd(struct file *file, void *priv,
				  struct v4l2_encoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_ENC_CMD_STOP:
	case V4L2_ENC_CMD_START:
		cmd->flags = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_encoder_cmd(struct file *file, void *priv,
			      struct v4l2_encoder_cmd *cmd)
{
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = vidioc_try_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	if (cmd->cmd == V4L2_ENC_CMD_STOP) {
		struct vb2_queue *src_vq = v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
		struct vb2_queue *dst_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

		if (!vb2_is_streaming(src_vq) || !vb2_is_streaming(dst_vq))
			return 0;

		WRITE_ONCE(ctx->draining, true);
		smp_mb();
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	} else if (cmd->cmd == V4L2_ENC_CMD_START) {
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		WRITE_ONCE(ctx->draining, false);
		ctx->eos_sent = false;
		smp_mb();
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
	}
	return 0;
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops mt6789_venc_ioctl_ops = {
	.vidioc_querycap		= vidioc_querycap,
	.vidioc_enum_fmt_vid_out	= vidioc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= vidioc_enum_fmt_cap,
	.vidioc_enum_framesizes		= vidioc_enum_framesizes,

	.vidioc_g_fmt_vid_out_mplane	= vidioc_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane	= vidioc_g_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane	= vidioc_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane	= vidioc_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane	= vidioc_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane	= vidioc_s_fmt_cap,

	.vidioc_g_selection		= vidioc_g_selection,
	.vidioc_s_selection		= vidioc_s_selection,
	.vidioc_g_parm			= vidioc_g_parm,
	.vidioc_s_parm			= vidioc_s_parm,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd		= vidioc_try_encoder_cmd,
	.vidioc_encoder_cmd		= vidioc_encoder_cmd,
	.vidioc_subscribe_event		= vidioc_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ---- V4L2 controls ---- */

static int mt6789_venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mt6789_venc_ctx *ctx = ctrl_to_ctx(ctrl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->params.bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->params.bitrate_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->params.gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_keyframe = true;
		break;
	case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
		ctx->params.header_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		ctx->params.prepend_spspps = ctrl->val != 0;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->params.frame_rc_en = ctrl->val != 0;
		break;
	case V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE:
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE:
		break;
	case V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY:
		ctx->params.const_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		ctx->params.h264_profile = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		ctx->params.h264_level = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE:
		ctx->params.h264_entropy = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		ctx->params.h264_i_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		ctx->params.h264_p_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		ctx->params.h264_min_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		ctx->params.h264_max_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		ctx->params.hevc_profile = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_TIER:
		ctx->params.hevc_tier = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL:
		ctx->params.hevc_level = ctrl->val;
		ctx->hdr_ready = false;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		ctx->params.hevc_i_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		ctx->params.hevc_p_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
		ctx->params.hevc_min_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
		ctx->params.hevc_max_qp = ctrl->val;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_ctrl_ops mt6789_venc_ctrl_ops = {
	.s_ctrl = mt6789_venc_s_ctrl,
};

static int mt6789_venc_ctrls_setup(struct mt6789_venc_ctx *ctx)
{
	struct v4l2_ctrl_handler *h = &ctx->ctrl_handler;
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(h, 28);

	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE,
			  64000, 40000000, 1, 4000000);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE,
			  0, 1023, 1, 30);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       0,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR,
			  0, 1, 1, 1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE,
			  0, 1, 1, 1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_MB_RC_ENABLE,
			  0, 1, 1, 1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_B_FRAMES,
			  0, 0, 1, 0);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY,
			  1, 51, 1, 26);

	ctrl = v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
				 V4L2_CID_MIN_BUFFERS_FOR_OUTPUT,
				 1, 1, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctrl = v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 1, 1, 1, 1);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* H.264 controls */
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       BIT(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_H264_LEVEL_4_1);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
			       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, 0,
			       V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE,
			       V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED,
			       0,
			       V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP,
			  1, 51, 1, 22);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP,
			  1, 51, 1, 23);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MIN_QP,
			  1, 51, 1, 1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MAX_QP,
			  1, 51, 1, 51);

	/* HEVC controls (8-bit Main profile supported on MT6789) */
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN, 0,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_TIER,
			       V4L2_MPEG_VIDEO_HEVC_TIER_HIGH, 0,
			       V4L2_MPEG_VIDEO_HEVC_TIER_MAIN);
	v4l2_ctrl_new_std_menu(h, &mt6789_venc_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1, 0,
			       V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP,
			  1, 51, 1, 22);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP,
			  1, 51, 1, 23);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP,
			  1, 51, 1, 1);
	v4l2_ctrl_new_std(h, &mt6789_venc_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP,
			  1, 51, 1, 51);

	if (h->error) {
		int err = h->error;

		v4l2_ctrl_handler_free(h);
		return err;
	}

	v4l2_ctrl_handler_setup(h);
	return 0;
}

/* ---- File ops ---- */

static int mt6789_venc_queue_init(void *priv, struct vb2_queue *src_vq,
				  struct vb2_queue *dst_vq)
{
	struct mt6789_venc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mt6789_venc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mt6789_venc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;
	return vb2_queue_init(dst_vq);
}

static int mt6789_venc_open(struct file *file)
{
	struct mt6789_venc_dev *dev = video_drvdata(file);
	struct mt6789_venc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	INIT_WORK(&ctx->encode_work, mt6789_venc_encode_work);

	/* Default formats & timing */
	ctx->out_fmt = mt6789_venc_default_fmt(MT6789_FMT_OUTPUT);
	ctx->cap_fmt = mt6789_venc_default_fmt(MT6789_FMT_CAPTURE);
	ctx->out_pix.width = MT6789_VENC_DEF_W;
	ctx->out_pix.height = MT6789_VENC_DEF_H;
	mt6789_venc_fill_out_pix(&ctx->out_pix, ctx->out_fmt);
	ctx->crop.width = ctx->out_pix.width;
	ctx->crop.height = ctx->out_pix.height;
	mt6789_venc_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt,
				 ctx->crop.width, ctx->crop.height);
	ctx->params.fps_num = 30;
	ctx->params.fps_den = 1;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	ret = mt6789_venc_ctrls_setup(ctx);
	if (ret)
		goto err_fh;
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;

	mutex_lock(&dev->dev_mutex);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    mt6789_venc_queue_init);
	mutex_unlock(&dev->dev_mutex);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}
	/* Allow job_ready() to run when OUTPUT queue is empty (drain / sep hdr) */
	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int mt6789_venc_release(struct file *file)
{
	struct mt6789_venc_dev *dev = video_drvdata(file);
	struct mt6789_venc_ctx *ctx = file_to_ctx(file);

	mutex_lock(&dev->dev_mutex);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	flush_work(&ctx->encode_work);
	mt6789_venc_deinit_stream(ctx);
	mutex_unlock(&dev->dev_mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mt6789_venc_fops = {
	.owner = THIS_MODULE,
	.open = mt6789_venc_open,
	.release = mt6789_venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- Runtime PM & Platform Driver ---- */

static int mt6789_venc_runtime_resume(struct device *d)
{
	struct mt6789_venc_dev *dev = dev_get_drvdata(d);

	return clk_bulk_prepare_enable(dev->num_clks, dev->clks);
}

static int mt6789_venc_runtime_suspend(struct device *d)
{
	struct mt6789_venc_dev *dev = dev_get_drvdata(d);

	dev->last_ctx = NULL;
	clk_bulk_disable_unprepare(dev->num_clks, dev->clks);
	return 0;
}

static const struct dev_pm_ops mt6789_venc_pm_ops = {
	SET_RUNTIME_PM_OPS(mt6789_venc_runtime_suspend,
			   mt6789_venc_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static int mt6789_venc_probe(struct platform_device *pdev)
{
	struct device *d = &pdev->dev;
	struct mt6789_venc_dev *dev;
	int ret;

	dev = devm_kzalloc(d, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->dev = d;
	platform_set_drvdata(pdev, dev);

	dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dev->base))
		return PTR_ERR(dev->base);

	dev->irq = platform_get_irq(pdev, 0);
	if (dev->irq < 0)
		return dev->irq;

	dev->num_clks = devm_clk_bulk_get_all(d, &dev->clks);
	if (dev->num_clks < 0)
		return dev_err_probe(d, dev->num_clks, "failed to get clocks\n");

	/* MT6789 IOMMU larb7 maps into Region 1 (0x1_0000_0000 .. 0x1_ffff_ffff) */
	ret = dma_set_mask_and_coherent(d, DMA_BIT_MASK(34));
	if (ret)
		return dev_err_probe(d, ret, "failed to set 34-bit DMA mask\n");

	mutex_init(&dev->dev_mutex);
	mutex_init(&dev->hw_mutex);
	spin_lock_init(&dev->irq_lock);
	init_completion(&dev->irq_done);

	dev->encode_wq = alloc_ordered_workqueue(MT6789_VENC_NAME, 0);
	if (!dev->encode_wq)
		return -ENOMEM;

	ret = devm_request_irq(d, dev->irq, mt6789_venc_irq_handler, 0,
			       dev_name(d), dev);
	if (ret) {
		dev_err_probe(d, ret, "failed to request IRQ %d\n", dev->irq);
		goto err_wq;
	}

	ret = v4l2_device_register(d, &dev->v4l2_dev);
	if (ret)
		goto err_wq;

	dev->m2m_dev = v4l2_m2m_init(&mt6789_venc_m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		ret = PTR_ERR(dev->m2m_dev);
		goto err_v4l2;
	}

	dev->vdev.fops = &mt6789_venc_fops;
	dev->vdev.ioctl_ops = &mt6789_venc_ioctl_ops;
	dev->vdev.minor = -1;
	dev->vdev.release = video_device_release_empty;
	dev->vdev.lock = &dev->dev_mutex;
	dev->vdev.v4l2_dev = &dev->v4l2_dev;
	dev->vdev.vfl_dir = VFL_DIR_M2M;
	dev->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(dev->vdev.name, MT6789_VENC_NAME, sizeof(dev->vdev.name));
	video_set_drvdata(&dev->vdev, dev);

	pm_runtime_set_autosuspend_delay(d, 500);
	pm_runtime_use_autosuspend(d);
	pm_runtime_enable(d);

	ret = video_register_device(&dev->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(d, "failed to register video device: %d\n", ret);
		goto err_pm;
	}

	dev_info(d, "MediaTek MT6789 hardware video encoder registered as /dev/%s (H.264, HEVC)\n",
		 video_device_node_name(&dev->vdev));
	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(d);
	pm_runtime_disable(d);
	v4l2_m2m_release(dev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_wq:
	destroy_workqueue(dev->encode_wq);
	return ret;
}

static void mt6789_venc_remove(struct platform_device *pdev)
{
	struct mt6789_venc_dev *dev = platform_get_drvdata(pdev);

	video_unregister_device(&dev->vdev);
	v4l2_m2m_release(dev->m2m_dev);
	v4l2_device_unregister(&dev->v4l2_dev);
	destroy_workqueue(dev->encode_wq);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mt6789_venc_of_match[] = {
	{ .compatible = "mediatek,mt6789-venc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6789_venc_of_match);

static struct platform_driver mt6789_venc_driver = {
	.probe = mt6789_venc_probe,
	.remove = mt6789_venc_remove,
	.driver = {
		.name = MT6789_VENC_NAME,
		.of_match_table = mt6789_venc_of_match,
		.pm = &mt6789_venc_pm_ops,
	},
};
module_platform_driver(mt6789_venc_driver);

MODULE_DESCRIPTION("MediaTek MT6789 hardware video encoder (H.264 / HEVC)");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(MT6789_VENC_FW_H264);
MODULE_FIRMWARE(MT6789_VENC_FW_HEVC_VBR);
MODULE_FIRMWARE(MT6789_VENC_FW_HEVC_CBR);
