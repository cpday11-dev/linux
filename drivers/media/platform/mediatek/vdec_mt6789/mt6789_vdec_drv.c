// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6789 (Helio G99) V4L2 M2M stateful hardware video decoder driver.
 *
 * Direct-MMIO single-core hardware decoder exposing stateful V4L2-M2M
 * interfaces with linear NV12 / NV12M CAPTURE output (detiled from native
 * MT6789 MM21 16x32 macroblock-tiled DPB buffers) for FFmpeg *_v4l2m2m
 * and Firefox hardware video decoding.
 */

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mt6789_vdec.h"
#include "mt6789_vdec_regs.h"

static const struct mt6789_vdec_fmt mt6789_vdec_fmts[] = {
	/* Compressed input formats (OUTPUT queue) */
	{
		.fourcc = V4L2_PIX_FMT_H264,
		.type = MT6789_VDEC_FMT_OUTPUT,
		.num_planes = 1,
		.max_w = MT6789_VDEC_MAX_W,
		.max_h = MT6789_VDEC_MAX_H,
		.ops = &mt6789_vdec_h264_ops,
	},
	{
		.fourcc = V4L2_PIX_FMT_HEVC,
		.type = MT6789_VDEC_FMT_OUTPUT,
		.num_planes = 1,
		.max_w = MT6789_VDEC_MAX_W,
		.max_h = MT6789_VDEC_MAX_H,
		.ops = &mt6789_vdec_hevc_ops,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP9,
		.type = MT6789_VDEC_FMT_OUTPUT,
		.num_planes = 1,
		.max_w = MT6789_VDEC_MAX_W,
		.max_h = MT6789_VDEC_MAX_H,
		.ops = &mt6789_vdec_vp9_ops,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8,
		.type = MT6789_VDEC_FMT_OUTPUT,
		.num_planes = 1,
		.max_w = 2048,
		.max_h = 1088,
		.ops = &mt6789_vdec_vp8_ops,
	},
	/* Linear decoded output formats (CAPTURE queue) */
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.type = MT6789_VDEC_FMT_CAPTURE,
		.num_planes = 1,
		.max_w = MT6789_VDEC_MAX_W,
		.max_h = MT6789_VDEC_MAX_H,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12M,
		.type = MT6789_VDEC_FMT_CAPTURE,
		.num_planes = 2,
		.max_w = MT6789_VDEC_MAX_W,
		.max_h = MT6789_VDEC_MAX_H,
	},
};

static inline struct mt6789_vdec_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct mt6789_vdec_ctx, fh);
}

static inline struct mt6789_vdec_ctx *file_to_ctx(struct file *file)
{
	return fh_to_ctx(file_to_v4l2_fh(file));
}

static const struct mt6789_vdec_fmt *
mt6789_vdec_find_fmt(u32 fourcc, enum mt6789_vdec_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_vdec_fmts); i++) {
		if (mt6789_vdec_fmts[i].type == type &&
		    mt6789_vdec_fmts[i].fourcc == fourcc)
			return &mt6789_vdec_fmts[i];
	}
	return NULL;
}

static const struct mt6789_vdec_fmt *
mt6789_vdec_default_fmt(enum mt6789_vdec_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_vdec_fmts); i++) {
		if (mt6789_vdec_fmts[i].type == type)
			return &mt6789_vdec_fmts[i];
	}
	return &mt6789_vdec_fmts[0];
}

/* ---- Shared DMA, DPB, and HW IRQ helpers ---- */

int mt6789_vdec_alloc_dma(struct mt6789_vdec_dev *dev,
			  struct mt6789_vdec_dma_buf *buf, size_t size,
			  bool noncoherent)
{
	size_t aligned = PAGE_ALIGN(size);

	if (noncoherent && get_order(aligned) <= MAX_PAGE_ORDER) {
		buf->va = dma_alloc_noncoherent(dev->dev, aligned, &buf->dma,
						DMA_BIDIRECTIONAL,
						GFP_KERNEL | __GFP_NOWARN);
		if (buf->va) {
			memset(buf->va, 0, aligned);
			dma_sync_single_for_device(dev->dev, buf->dma, aligned,
						   DMA_TO_DEVICE);
			buf->size = aligned;
			buf->noncoherent = true;
			return 0;
		}
		/* Fall back to coherent if noncoherent pool unavailable */
	}

	buf->va = dma_alloc_coherent(dev->dev, aligned, &buf->dma, GFP_KERNEL);
	if (!buf->va)
		return -ENOMEM;

	buf->size = aligned;
	buf->noncoherent = false;
	return 0;
}

void mt6789_vdec_free_dma(struct mt6789_vdec_dev *dev,
			  struct mt6789_vdec_dma_buf *buf)
{
	if (!buf->va)
		return;

	if (buf->noncoherent)
		dma_free_noncoherent(dev->dev, buf->size, buf->va, buf->dma,
				     DMA_BIDIRECTIONAL);
	else
		dma_free_coherent(dev->dev, buf->size, buf->va, buf->dma);

	buf->va = NULL;
	buf->dma = 0;
	buf->size = 0;
	buf->noncoherent = false;
}

int mt6789_vdec_ensure_bs_buf(struct mt6789_vdec_ctx *ctx, size_t payload_size)
{
	size_t need = PAGE_ALIGN(payload_size + 2048);

	if (ctx->bs_buf.va && ctx->bs_buf.size >= need)
		return 0;

	mt6789_vdec_free_dma(ctx->dev, &ctx->bs_buf);
	return mt6789_vdec_alloc_dma(ctx->dev, &ctx->bs_buf, need, false);
}

void mt6789_vdec_free_dpb(struct mt6789_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < MT6789_VDEC_MAX_DPB; i++) {
		mt6789_vdec_free_dma(ctx->dev, &ctx->dpb[i].yuv);
		memset(&ctx->dpb[i], 0, sizeof(ctx->dpb[i]));
	}
	ctx->dpb_count = 0;
	ctx->dpb_w = 0;
	ctx->dpb_h = 0;
	ctx->out_head = 0;
	ctx->out_tail = 0;
	ctx->out_count = 0;
}

int mt6789_vdec_ensure_dpb(struct mt6789_vdec_ctx *ctx, u32 count,
			   u32 width, u32 height)
{
	u32 aw = ALIGN(width, 16);
	u32 ah = ALIGN(height, 32);
	u32 y_size = ALIGN(aw * ah, 512);
	size_t total = (size_t)y_size + (size_t)(y_size / 2) + 4096;
	unsigned int i;
	int ret;

	if (count > MT6789_VDEC_MAX_DPB)
		count = MT6789_VDEC_MAX_DPB;

	if (ctx->dpb_count >= count && ctx->dpb_w == aw && ctx->dpb_h == ah)
		return 0;

	mt6789_vdec_free_dpb(ctx);

	for (i = 0; i < count; i++) {
		ret = mt6789_vdec_alloc_dma(ctx->dev, &ctx->dpb[i].yuv, total,
					    true);
		if (ret) {
			mt6789_vdec_free_dpb(ctx);
			return ret;
		}
		ctx->dpb[i].width = width;
		ctx->dpb[i].height = height;
		ctx->dpb[i].aligned_w = aw;
		ctx->dpb[i].aligned_h = ah;
		ctx->dpb[i].y_size = y_size;
		ctx->dpb[i].c_offset = y_size;
	}

	ctx->dpb_count = count;
	ctx->dpb_w = aw;
	ctx->dpb_h = ah;
	return 0;
}

int mt6789_vdec_get_free_dpb(struct mt6789_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ctx->dpb_count; i++) {
		if (!ctx->dpb[i].ref_mask && !ctx->dpb[i].display_cnt)
			return (int)i;
	}
	return -EBUSY;
}

int mt6789_vdec_queue_display(struct mt6789_vdec_ctx *ctx, int dpb_idx,
			      u64 timestamp, bool error)
{
	struct mt6789_vdec_out_entry *e;

	if (ctx->out_count >= MT6789_VDEC_OUT_RING_SIZE)
		return -ENOSPC;
	if (dpb_idx < 0 || dpb_idx >= (int)ctx->dpb_count)
		return -EINVAL;

	e = &ctx->out_ring[ctx->out_tail];
	e->dpb_idx = dpb_idx;
	e->timestamp = timestamp;
	e->error = error;

	ctx->dpb[dpb_idx].display_cnt++;
	ctx->out_tail = (ctx->out_tail + 1) % MT6789_VDEC_OUT_RING_SIZE;
	ctx->out_count++;
	return 0;
}

void mt6789_vdec_gcon_write(struct mt6789_vdec_dev *dev, u32 reg, u32 val)
{
	regmap_write(dev->vdecsys, reg, val);
}

void mt6789_vdec_socgcon_write(struct mt6789_vdec_dev *dev, u32 reg, u32 val)
{
	writel(val, dev->soc_gcon + reg);
}

static irqreturn_t mt6789_vdec_irq_handler(int irq, void *priv)
{
	struct mt6789_vdec_dev *dev = priv;
	u32 status;
	unsigned long flags;

	status = vdec_misc_r(dev->core, VDEC_MISC_IRQ_STATUS);
	if (!(status & VDEC_MISC_IRQ_BIT_DONE))
		return IRQ_NONE;

	/* Exact MT6789 VDEC IRQ clear sequence from stock mtk-vcodec-common */
	vdec_misc_w(dev->core, VDEC_MISC_IRQ_STATUS,
		    status | VDEC_MISC_IRQ_CLR_SET);
	status = vdec_misc_r(dev->core, VDEC_MISC_IRQ_STATUS);
	vdec_misc_w(dev->core, VDEC_MISC_IRQ_STATUS,
		    status & ~VDEC_MISC_IRQ_CLR_BIT);

	spin_lock_irqsave(&dev->irq_lock, flags);
	dev->irq_status |= status;
	if (dev->irq_armed) {
		dev->irq_armed = false;
		complete(&dev->irq_done);
	}
	spin_unlock_irqrestore(&dev->irq_lock, flags);

	return IRQ_HANDLED;
}

void mt6789_vdec_arm_irq(struct mt6789_vdec_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	dev->irq_status = 0;
	dev->irq_armed = true;
	reinit_completion(&dev->irq_done);
	spin_unlock_irqrestore(&dev->irq_lock, flags);
}

int mt6789_vdec_wait_irq(struct mt6789_vdec_dev *dev, u32 timeout_ms)
{
	unsigned long rem, flags;

	rem = wait_for_completion_timeout(&dev->irq_done,
					  msecs_to_jiffies(timeout_ms));
	if (!rem) {
		spin_lock_irqsave(&dev->irq_lock, flags);
		dev->irq_armed = false;
		spin_unlock_irqrestore(&dev->irq_lock, flags);
		dev_err(dev->dev,
			"VDEC IRQ timeout: misc_a4=0x%x misc_19c=0x%x vld_f4=0x%x vp8_170=0x%x vp8_174=0x%x\n",
			vdec_misc_r(dev->core, VDEC_MISC_IRQ_STATUS),
			vdec_misc_r(dev->core, VDEC_MISC_ERR_STATUS),
			vdec_vld_r(dev->core, VDEC_VLD_INPUT_STATUS),
			vdec_vp8vld_r(dev->core, VDEC_VP8VLD_STATUS0),
			vdec_vp8vld_r(dev->core, VDEC_VP8VLD_STATUS1));
		return -ETIMEDOUT;
	}
	return 0;
}

/* ---- Format calculation helpers ---- */

static void mt6789_vdec_fill_cap_pix(struct v4l2_pix_format_mplane *pix,
				     const struct mt6789_vdec_fmt *fmt,
				     u32 width, u32 height)
{
	u32 w = ALIGN(clamp_t(u32, width, MT6789_VDEC_MIN_W, fmt->max_w), 2);
	u32 h = ALIGN(clamp_t(u32, height, MT6789_VDEC_MIN_H, fmt->max_h), 2);
	u32 stride = ALIGN(w, 64);

	pix->width = w;
	pix->height = h;
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = fmt->num_planes;

	if (fmt->fourcc == V4L2_PIX_FMT_NV12M) {
		pix->plane_fmt[0].bytesperline = stride;
		pix->plane_fmt[0].sizeimage = stride * h;
		pix->plane_fmt[1].bytesperline = stride;
		pix->plane_fmt[1].sizeimage = stride * (h / 2);
	} else {
		/* V4L2_PIX_FMT_NV12 single contiguous plane */
		pix->plane_fmt[0].bytesperline = stride;
		pix->plane_fmt[0].sizeimage = stride * h * 3 / 2;
	}
}

static void mt6789_vdec_fill_out_pix(struct v4l2_pix_format_mplane *pix,
				     const struct mt6789_vdec_fmt *fmt,
				     u32 width, u32 height, u32 sizeimage)
{
	u32 w = width ? clamp_t(u32, width, MT6789_VDEC_MIN_W, fmt->max_w) : 0;
	u32 h = height ? clamp_t(u32, height, MT6789_VDEC_MIN_H, fmt->max_h) : 0;
	u32 min_sz = max_t(u32, MT6789_VDEC_DEF_BS_SIZE,
			   (w && h) ? (ALIGN(w, 16) * ALIGN(h, 16) * 3 / 2) : 0);

	pix->width = w;
	pix->height = h;
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	pix->plane_fmt[0].sizeimage = clamp_t(u32, max(sizeimage, min_sz),
					      SZ_64K, SZ_16M);
}

static void mt6789_vdec_queue_source_change(struct mt6789_vdec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mt6789_vdec_queue_eos(struct mt6789_vdec_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mt6789_vdec_update_resolution(struct mt6789_vdec_ctx *ctx,
					  u32 w, u32 h, u32 min_dpb)
{
	struct vb2_queue *dst_vq;
	u32 old_w = ctx->cap_pix.width;
	u32 old_h = ctx->cap_pix.height;
	bool need_drc;

	w = clamp_t(u32, w, MT6789_VDEC_MIN_W, ctx->out_fmt->max_w);
	h = clamp_t(u32, h, MT6789_VDEC_MIN_H, ctx->out_fmt->max_h);

	ctx->crop.left = 0;
	ctx->crop.top = 0;
	ctx->crop.width = w;
	ctx->crop.height = h;
	ctx->out_pix.width = w;
	ctx->out_pix.height = h;
	mt6789_vdec_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt, w, h);

	if (ctx->min_cap_ctrl)
		__v4l2_ctrl_s_ctrl(ctx->min_cap_ctrl,
				   clamp_t(s32, min_dpb, 2, 16));

	dst_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				 V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	/*
	 * Emit SOURCE_CHANGE if CAPTURE isn't allocated yet (standard V4L2
	 * probe flow) OR if CAPTURE buffers are already allocated/streaming
	 * with incompatible dimensions (mid-stream or initial mismatch DRC).
	 */
	if (!vb2_is_busy(dst_vq)) {
		mt6789_vdec_queue_source_change(ctx);
		return;
	}

	need_drc = (ctx->cap_pix.width != old_w) ||
		   (ctx->cap_pix.height != old_h);
	if (need_drc) {
		ctx->drc_pending = true;
		mt6789_vdec_queue_source_change(ctx);
	}
}

/* ---- Deliver one frame from out_ring into a CAPTURE vb2 buffer ---- */

static bool mt6789_vdec_deliver_one(struct mt6789_vdec_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst_vb;
	struct mt6789_vdec_out_entry *e;
	struct mt6789_vdec_dpb_buf *dpb;
	u8 *dst_y, *dst_uv;
	u32 y_stride, uv_stride;

	if (!ctx->out_count)
		return false;

	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!dst_vb)
		return false;

	e = &ctx->out_ring[ctx->out_head];
	ctx->out_head = (ctx->out_head + 1) % MT6789_VDEC_OUT_RING_SIZE;
	ctx->out_count--;

	dpb = &ctx->dpb[e->dpb_idx];

	if (!e->error && dpb->yuv.va) {
		if (dpb->yuv.noncoherent)
			dma_sync_single_for_cpu(ctx->dev->dev, dpb->yuv.dma,
						dpb->yuv.size,
						DMA_FROM_DEVICE);

		dst_y = vb2_plane_vaddr(&dst_vb->vb2_buf, 0);
		y_stride = ctx->cap_pix.plane_fmt[0].bytesperline;

		if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_NV12M) {
			dst_uv = vb2_plane_vaddr(&dst_vb->vb2_buf, 1);
			uv_stride = ctx->cap_pix.plane_fmt[1].bytesperline;
			vb2_set_plane_payload(&dst_vb->vb2_buf, 0,
					      ctx->cap_pix.plane_fmt[0].sizeimage);
			vb2_set_plane_payload(&dst_vb->vb2_buf, 1,
					      ctx->cap_pix.plane_fmt[1].sizeimage);
		} else {
			dst_uv = dst_y ? (dst_y + (size_t)y_stride *
					  ctx->cap_pix.height) : NULL;
			uv_stride = y_stride;
			vb2_set_plane_payload(&dst_vb->vb2_buf, 0,
					      ctx->cap_pix.plane_fmt[0].sizeimage);
		}

		if (dst_y && dst_uv) {
			mt6789_vdec_mm21_to_nv12(
				dpb->yuv.va,
				(const u8 *)dpb->yuv.va + dpb->c_offset,
				dpb->aligned_w, dpb->aligned_h,
				dst_y, y_stride, dst_uv, uv_stride,
				min(dpb->width, ctx->cap_pix.width),
				min(dpb->height, ctx->cap_pix.height));
		}
	} else {
		vb2_set_plane_payload(&dst_vb->vb2_buf, 0, 0);
		if (ctx->cap_fmt->num_planes > 1)
			vb2_set_plane_payload(&dst_vb->vb2_buf, 1, 0);
	}

	if (dpb->display_cnt)
		dpb->display_cnt--;

	dst_vb->vb2_buf.timestamp = e->timestamp;
	dst_vb->field = V4L2_FIELD_NONE;
	dst_vb->sequence = ctx->cap_seq++;
	dst_vb->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			   V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);

	v4l2_m2m_buf_done(dst_vb, e->error ? VB2_BUF_STATE_ERROR :
					     VB2_BUF_STATE_DONE);
	return true;
}

static void mt6789_vdec_finish_eos(struct mt6789_vdec_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst_vb;

	if (ctx->eos_sent)
		return;

	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!dst_vb)
		return;

	vb2_set_plane_payload(&dst_vb->vb2_buf, 0, 0);
	if (ctx->cap_fmt->num_planes > 1)
		vb2_set_plane_payload(&dst_vb->vb2_buf, 1, 0);

	dst_vb->flags |= V4L2_BUF_FLAG_LAST;
	dst_vb->field = V4L2_FIELD_NONE;
	dst_vb->sequence = ctx->cap_seq++;
	v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);

	ctx->eos_sent = true;
	ctx->draining = false;
	mt6789_vdec_queue_eos(ctx);
	v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
}

/* ---- M2M Worker ---- */

static void mt6789_vdec_decode_work(struct work_struct *work)
{
	struct mt6789_vdec_ctx *ctx =
		container_of(work, struct mt6789_vdec_ctx, decode_work);
	struct mt6789_vdec_dev *dev = ctx->dev;
	const struct mt6789_vdec_ops *ops = ctx->out_fmt->ops;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	const u8 *src_va;
	size_t payload;
	u64 ts;
	int ret;

	/* First drain any already-decoded frames awaiting CAPTURE buffers */
	while (ctx->out_count && v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		mt6789_vdec_deliver_one(ctx);

	/* If waiting on CAPTURE reallocation after DRC, emit LAST marker */
	if (ctx->drc_pending) {
		if (!ctx->out_count &&
		    v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx)) {
			dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
			if (dst_vb) {
				vb2_set_plane_payload(&dst_vb->vb2_buf, 0, 0);
				if (ctx->cap_fmt->num_planes > 1)
					vb2_set_plane_payload(&dst_vb->vb2_buf,
							      1, 0);
				dst_vb->flags |= V4L2_BUF_FLAG_LAST;
				v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
			}
		}
		goto done;
	}

	/* Decode one OUTPUT buffer if we have one and room in out_ring */
	src_vb = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	if (src_vb && ctx->out_count <= MT6789_VDEC_OUT_RING_SIZE - 8) {
		payload = vb2_get_plane_payload(&src_vb->vb2_buf, 0);
		src_va = vb2_plane_vaddr(&src_vb->vb2_buf, 0);
		ts = src_vb->vb2_buf.timestamp;

		/* Probe header before decode to catch mid-stream DRC */
		if (ops && ops->probe_header && src_va && payload > 0) {
			u32 w = 0, h = 0, min_dpb = 4;

			if (ops->probe_header(ctx, src_va, payload,
					      &w, &h, &min_dpb) == 0) {
				if (!ctx->header_parsed ||
				    w != ctx->crop.width ||
				    h != ctx->crop.height) {
					ctx->header_parsed = true;
					mt6789_vdec_update_resolution(ctx, w, h,
								      min_dpb);
					if (ctx->drc_pending) {
						/* Leave src_vb queued for after DRC */
						goto done;
					}
				}
			}
		}

		src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		src_vb->sequence = ctx->out_seq++;

		if (!src_va || payload == 0) {
			/* Empty buffer signals EOS */
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
			ctx->draining = true;
		} else {
			ret = pm_runtime_resume_and_get(dev->dev);
			if (ret < 0) {
				dev_err(dev->dev,
					"pm_runtime_resume_and_get failed: %d\n",
					ret);
				v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
				goto done;
			}

			mutex_lock(&dev->hw_mutex);
			if (!ctx->codec_inited && ops && ops->init) {
				ret = ops->init(ctx);
				if (!ret)
					ctx->codec_inited = true;
			} else {
				ret = 0;
			}

			if (!ret && ops && ops->decode)
				ret = ops->decode(ctx, src_va, payload, ts);

			dev->last_ctx = ctx;
			mutex_unlock(&dev->hw_mutex);

			pm_runtime_mark_last_busy(dev->dev);
			pm_runtime_put_autosuspend(dev->dev);

			v4l2_m2m_buf_done(src_vb, ret ? VB2_BUF_STATE_ERROR :
							VB2_BUF_STATE_DONE);
		}

		/* Immediately deliver any newly decoded frame(s) */
		while (ctx->out_count &&
		       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
			mt6789_vdec_deliver_one(ctx);
	}

	/* Handle EOS / drain once all OUTPUT buffers are consumed */
	if (ctx->draining && !v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx)) {
		if (!ctx->flushed) {
			if (ctx->codec_inited && ops && ops->flush)
				ops->flush(ctx);
			ctx->flushed = true;
		}

		while (ctx->out_count &&
		       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
			mt6789_vdec_deliver_one(ctx);

		if (!ctx->out_count)
			mt6789_vdec_finish_eos(ctx);
	}

done:
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

static int mt6789_vdec_job_ready(void *priv)
{
	struct mt6789_vdec_ctx *ctx = priv;
	u32 n_src = v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx);
	u32 n_dst = v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx);

	if (ctx->drc_pending)
		return n_dst > 0;

	if (ctx->out_count > 0 && n_dst > 0)
		return 1;

	if (n_src > 0 && n_dst > 0)
		return 1;

	if (ctx->draining && !ctx->eos_sent && (n_dst > 0 || !ctx->flushed))
		return 1;

	return 0;
}

static void mt6789_vdec_device_run(void *priv)
{
	struct mt6789_vdec_ctx *ctx = priv;

	queue_work(ctx->dev->decode_wq, &ctx->decode_work);
}

static const struct v4l2_m2m_ops mt6789_vdec_m2m_ops = {
	.device_run = mt6789_vdec_device_run,
	.job_ready = mt6789_vdec_job_ready,
};

/* ---- VB2 Queue Ops ---- */

static int mt6789_vdec_queue_setup(struct vb2_queue *vq,
				   unsigned int *num_buffers,
				   unsigned int *num_planes,
				   unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct mt6789_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->out_pix : &ctx->cap_pix;
	unsigned int i;

	if (*num_planes) {
		if (*num_planes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < pix->num_planes; i++) {
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		}
		return 0;
	}

	*num_planes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;

	if (V4L2_TYPE_IS_CAPTURE(vq->type) && *num_buffers < 2)
		*num_buffers = 2;

	return 0;
}

static int mt6789_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mt6789_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		&ctx->out_pix : &ctx->cap_pix;
	unsigned int i;

	for (i = 0; i < pix->num_planes; i++) {
		if (vb2_plane_size(vb, i) < pix->plane_fmt[i].sizeimage)
			return -EINVAL;
	}
	return 0;
}

static void mt6789_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mt6789_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_queue *dst_vq =
		v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	/*
	 * Standard V4L2 stateful header probe: if OUTPUT is streaming while
	 * CAPTURE has not started yet, parse the first bitstream header here
	 * so userspace immediately receives V4L2_EVENT_SOURCE_CHANGE.
	 */
	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) && !ctx->header_parsed &&
	    !vb2_is_streaming(dst_vq)) {
		const struct mt6789_vdec_ops *ops = ctx->out_fmt->ops;
		const u8 *va = vb2_plane_vaddr(vb, 0);
		size_t payload = vb2_get_plane_payload(vb, 0);
		u32 w = 0, h = 0, min_dpb = 4;

		if (ops && ops->probe_header && va && payload > 0 &&
		    ops->probe_header(ctx, va, payload, &w, &h, &min_dpb) == 0) {
			ctx->header_parsed = true;
			mt6789_vdec_update_resolution(ctx, w, h, min_dpb);
		}
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int mt6789_vdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mt6789_vdec_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->out_seq = 0;
		ctx->draining = false;
		ctx->flushed = false;
		ctx->eos_sent = false;
	} else {
		ctx->cap_seq = 0;
		ctx->drc_pending = false;
		ctx->eos_sent = false;
	}
	return 0;
}

static void mt6789_vdec_stop_streaming(struct vb2_queue *vq)
{
	struct mt6789_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	const struct mt6789_vdec_ops *ops = ctx->out_fmt->ops;
	struct vb2_v4l2_buffer *vb;

	flush_work(&ctx->decode_work);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		if (ctx->codec_inited && ops && ops->reset)
			ops->reset(ctx);
		ctx->out_head = 0;
		ctx->out_tail = 0;
		ctx->out_count = 0;
		for (unsigned int i = 0; i < ctx->dpb_count; i++)
			ctx->dpb[i].display_cnt = 0;
		ctx->draining = false;
		ctx->flushed = false;
		ctx->eos_sent = false;
	} else {
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		ctx->drc_pending = false;
		ctx->eos_sent = false;
	}
}

static const struct vb2_ops mt6789_vdec_vb2_ops = {
	.queue_setup = mt6789_vdec_queue_setup,
	.buf_prepare = mt6789_vdec_buf_prepare,
	.buf_queue = mt6789_vdec_buf_queue,
	.start_streaming = mt6789_vdec_start_streaming,
	.stop_streaming = mt6789_vdec_stop_streaming,
};

static int mt6789_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
				  struct vb2_queue *dst_vq)
{
	struct mt6789_vdec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mt6789_vdec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;
	src_vq->allow_zero_bytesused = true;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mt6789_vdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;
	return vb2_queue_init(dst_vq);
}

/* ---- V4L2 IOCTLs ---- */

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, MT6789_VDEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6789 VDEC", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mt6789-vdec", sizeof(cap->bus_info));
	return 0;
}

static int enum_fmt(struct v4l2_fmtdesc *f, enum mt6789_vdec_fmt_type type)
{
	unsigned int i, idx = 0;

	for (i = 0; i < ARRAY_SIZE(mt6789_vdec_fmts); i++) {
		if (mt6789_vdec_fmts[i].type != type)
			continue;
		if (idx == f->index) {
			f->pixelformat = mt6789_vdec_fmts[i].fourcc;
			if (type == MT6789_VDEC_FMT_OUTPUT)
				f->flags = V4L2_FMT_FLAG_COMPRESSED |
					   V4L2_FMT_FLAG_DYN_RESOLUTION;
			return 0;
		}
		idx++;
	}
	return -EINVAL;
}

static int vidioc_enum_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	return enum_fmt(f, MT6789_VDEC_FMT_OUTPUT);
}

static int vidioc_enum_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	return enum_fmt(f, MT6789_VDEC_FMT_CAPTURE);
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	const struct mt6789_vdec_fmt *fmt;

	if (fsize->index != 0)
		return -EINVAL;

	fmt = mt6789_vdec_find_fmt(fsize->pixel_format, MT6789_VDEC_FMT_OUTPUT);
	if (!fmt)
		fmt = mt6789_vdec_find_fmt(fsize->pixel_format,
					   MT6789_VDEC_FMT_CAPTURE);
	if (!fmt)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MT6789_VDEC_MIN_W;
	fsize->stepwise.max_width = fmt->max_w;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MT6789_VDEC_MIN_H;
	fsize->stepwise.max_height = fmt->max_h;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int vidioc_g_fmt_vid_out_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = ctx->out_pix;
	f->fmt.pix_mp.colorspace = ctx->colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->quantization;
	f->fmt.pix_mp.xfer_func = ctx->xfer_func;
	return 0;
}

static int vidioc_g_fmt_vid_cap_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);

	f->fmt.pix_mp = ctx->cap_pix;
	f->fmt.pix_mp.colorspace = ctx->colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->quantization;
	f->fmt.pix_mp.xfer_func = ctx->xfer_func;
	return 0;
}

static int vidioc_try_fmt_vid_out_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	const struct mt6789_vdec_fmt *fmt;

	fmt = mt6789_vdec_find_fmt(f->fmt.pix_mp.pixelformat,
				   MT6789_VDEC_FMT_OUTPUT);
	if (!fmt)
		fmt = mt6789_vdec_default_fmt(MT6789_VDEC_FMT_OUTPUT);

	mt6789_vdec_fill_out_pix(&f->fmt.pix_mp, fmt, f->fmt.pix_mp.width,
				 f->fmt.pix_mp.height,
				 f->fmt.pix_mp.plane_fmt[0].sizeimage);
	return 0;
}

static int vidioc_try_fmt_vid_cap_mplane(struct file *file, void *priv,
					 struct v4l2_format *f)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);
	const struct mt6789_vdec_fmt *fmt;
	u32 w = f->fmt.pix_mp.width ? f->fmt.pix_mp.width : ctx->cap_pix.width;
	u32 h = f->fmt.pix_mp.height ? f->fmt.pix_mp.height : ctx->cap_pix.height;

	fmt = mt6789_vdec_find_fmt(f->fmt.pix_mp.pixelformat,
				   MT6789_VDEC_FMT_CAPTURE);
	if (!fmt)
		fmt = mt6789_vdec_default_fmt(MT6789_VDEC_FMT_CAPTURE);

	mt6789_vdec_fill_cap_pix(&f->fmt.pix_mp, fmt, w, h);
	f->fmt.pix_mp.colorspace = ctx->colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->quantization;
	f->fmt.pix_mp.xfer_func = ctx->xfer_func;
	return 0;
}

static void mt6789_vdec_deinit_codec(struct mt6789_vdec_ctx *ctx)
{
	if (ctx->codec_inited && ctx->out_fmt && ctx->out_fmt->ops &&
	    ctx->out_fmt->ops->deinit) {
		ctx->out_fmt->ops->deinit(ctx);
		ctx->codec_inited = false;
	}
	mt6789_vdec_free_dpb(ctx);
	ctx->header_parsed = false;
}

static int vidioc_s_fmt_vid_out_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct vb2_queue *dst_vq =
		v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
				V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	const struct mt6789_vdec_fmt *fmt;

	if (vb2_is_busy(vq))
		return -EBUSY;

	vidioc_try_fmt_vid_out_mplane(file, priv, f);
	fmt = mt6789_vdec_find_fmt(f->fmt.pix_mp.pixelformat,
				   MT6789_VDEC_FMT_OUTPUT);
	if (!fmt)
		return -EINVAL;

	if (ctx->out_fmt != fmt)
		mt6789_vdec_deinit_codec(ctx);

	ctx->out_fmt = fmt;
	ctx->out_pix = f->fmt.pix_mp;
	ctx->colorspace = f->fmt.pix_mp.colorspace;
	ctx->ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	ctx->quantization = f->fmt.pix_mp.quantization;
	ctx->xfer_func = f->fmt.pix_mp.xfer_func;

	if (f->fmt.pix_mp.width && f->fmt.pix_mp.height &&
	    !vb2_is_busy(dst_vq)) {
		ctx->crop.left = 0;
		ctx->crop.top = 0;
		ctx->crop.width = f->fmt.pix_mp.width;
		ctx->crop.height = f->fmt.pix_mp.height;
		mt6789_vdec_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt,
					 f->fmt.pix_mp.width,
					 f->fmt.pix_mp.height);
	}
	return 0;
}

static int vidioc_s_fmt_vid_cap_mplane(struct file *file, void *priv,
				       struct v4l2_format *f)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	const struct mt6789_vdec_fmt *fmt;

	if (vb2_is_busy(vq))
		return -EBUSY;

	/* Preserve parsed bitstream dimensions if already known */
	if (ctx->header_parsed && ctx->crop.width && ctx->crop.height) {
		f->fmt.pix_mp.width = ctx->crop.width;
		f->fmt.pix_mp.height = ctx->crop.height;
	}

	vidioc_try_fmt_vid_cap_mplane(file, priv, f);
	fmt = mt6789_vdec_find_fmt(f->fmt.pix_mp.pixelformat,
				   MT6789_VDEC_FMT_CAPTURE);
	if (!fmt)
		return -EINVAL;

	ctx->cap_fmt = fmt;
	ctx->cap_pix = f->fmt.pix_mp;
	if (!ctx->header_parsed) {
		ctx->crop.left = 0;
		ctx->crop.top = 0;
		ctx->crop.width = ctx->cap_pix.width;
		ctx->crop.height = ctx->cap_pix.height;
	}
	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->cap_pix.width;
		s->r.height = ctx->cap_pix.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *cmd)
{
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		ctx->draining = true;
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		return 0;
	case V4L2_DEC_CMD_START:
		ctx->draining = false;
		ctx->flushed = false;
		ctx->eos_sent = false;
		v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
		v4l2_m2m_try_schedule(ctx->fh.m2m_ctx);
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops mt6789_vdec_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,
	.vidioc_enum_fmt_vid_out = vidioc_enum_fmt_vid_out,
	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt_vid_cap,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane = vidioc_g_fmt_vid_out_mplane,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_g_fmt_vid_cap_mplane,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt_vid_out_mplane,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt_vid_cap_mplane,
	.vidioc_s_fmt_vid_out_mplane = vidioc_s_fmt_vid_out_mplane,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_s_fmt_vid_cap_mplane,
	.vidioc_g_selection = vidioc_g_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vidioc_decoder_cmd,
	.vidioc_subscribe_event = vidioc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- File Ops ---- */

static int mt6789_vdec_open(struct file *file)
{
	struct mt6789_vdec_dev *dev = video_drvdata(file);
	struct mt6789_vdec_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	INIT_WORK(&ctx->decode_work, mt6789_vdec_decode_work);

	v4l2_fh_init(&ctx->fh, &dev->vdev);
	file->private_data = &ctx->fh;

	ctx->out_fmt = mt6789_vdec_default_fmt(MT6789_VDEC_FMT_OUTPUT);
	ctx->cap_fmt = mt6789_vdec_default_fmt(MT6789_VDEC_FMT_CAPTURE);
	ctx->colorspace = V4L2_COLORSPACE_REC709;
	ctx->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	ctx->quantization = V4L2_QUANTIZATION_DEFAULT;
	ctx->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	ctx->crop.left = 0;
	ctx->crop.top = 0;
	ctx->crop.width = MT6789_VDEC_DEF_W;
	ctx->crop.height = MT6789_VDEC_DEF_H;
	mt6789_vdec_fill_out_pix(&ctx->out_pix, ctx->out_fmt,
				 MT6789_VDEC_DEF_W, MT6789_VDEC_DEF_H,
				 MT6789_VDEC_DEF_BS_SIZE);
	mt6789_vdec_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt,
				 MT6789_VDEC_DEF_W, MT6789_VDEC_DEF_H);

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 1);
	ctx->min_cap_ctrl = v4l2_ctrl_new_std(
		&ctx->ctrl_handler, NULL,
		V4L2_CID_MIN_BUFFERS_FOR_CAPTURE, 2, 16, 1, 4);
	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		goto err_ctrls;
	}
	if (ctx->min_cap_ctrl)
		ctx->min_cap_ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;

	mutex_lock(&dev->dev_mutex);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx,
					    mt6789_vdec_queue_init);
	mutex_unlock(&dev->dev_mutex);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, true);
	v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, true);

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int mt6789_vdec_release(struct file *file)
{
	struct mt6789_vdec_dev *dev = video_drvdata(file);
	struct mt6789_vdec_ctx *ctx = file_to_ctx(file);

	mutex_lock(&dev->dev_mutex);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	flush_work(&ctx->decode_work);
	mt6789_vdec_deinit_codec(ctx);
	mt6789_vdec_free_dma(dev, &ctx->bs_buf);
	if (dev->last_ctx == ctx)
		dev->last_ctx = NULL;
	mutex_unlock(&dev->dev_mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mt6789_vdec_fops = {
	.owner = THIS_MODULE,
	.open = mt6789_vdec_open,
	.release = mt6789_vdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* ---- Runtime PM & Platform Driver ---- */

static int mt6789_vdec_runtime_resume(struct device *d)
{
	struct mt6789_vdec_dev *dev = dev_get_drvdata(d);

	return clk_bulk_prepare_enable(dev->num_clks, dev->clks);
}

static int mt6789_vdec_runtime_suspend(struct device *d)
{
	struct mt6789_vdec_dev *dev = dev_get_drvdata(d);

	dev->last_ctx = NULL;
	clk_bulk_disable_unprepare(dev->num_clks, dev->clks);
	return 0;
}

static const struct dev_pm_ops mt6789_vdec_pm_ops = {
	SET_RUNTIME_PM_OPS(mt6789_vdec_runtime_suspend,
			   mt6789_vdec_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static int mt6789_vdec_probe(struct platform_device *pdev)
{
	struct device *d = &pdev->dev;
	struct mt6789_vdec_dev *dev;
	int ret;

	dev = devm_kzalloc(d, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->dev = d;
	platform_set_drvdata(pdev, dev);

	dev->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(dev->core))
		return PTR_ERR(dev->core);

	dev->soc_gcon = devm_platform_ioremap_resource_byname(pdev, "soc_gcon");
	if (IS_ERR(dev->soc_gcon))
		return PTR_ERR(dev->soc_gcon);

	dev->vdecsys = syscon_regmap_lookup_by_phandle(d->of_node,
						       "mediatek,vdecsys");
	if (IS_ERR(dev->vdecsys))
		return dev_err_probe(d, PTR_ERR(dev->vdecsys),
				     "failed to get mediatek,vdecsys regmap\n");

	dev->irq = platform_get_irq(pdev, 0);
	if (dev->irq < 0)
		return dev->irq;

	dev->num_clks = devm_clk_bulk_get_all(d, &dev->clks);
	if (dev->num_clks < 0)
		return dev_err_probe(d, dev->num_clks, "failed to get clocks\n");

	/* MT6789 IOMMU larb4 maps into Region 1 (0x1_0000_0000 .. 0x1_ffff_ffff) */
	ret = dma_set_mask_and_coherent(d, DMA_BIT_MASK(34));
	if (ret)
		return dev_err_probe(d, ret, "failed to set 34-bit DMA mask\n");

	mutex_init(&dev->dev_mutex);
	mutex_init(&dev->hw_mutex);
	spin_lock_init(&dev->irq_lock);
	init_completion(&dev->irq_done);

	dev->decode_wq = alloc_ordered_workqueue(MT6789_VDEC_NAME, 0);
	if (!dev->decode_wq)
		return -ENOMEM;

	ret = devm_request_irq(d, dev->irq, mt6789_vdec_irq_handler, 0,
			       dev_name(d), dev);
	if (ret) {
		dev_err_probe(d, ret, "failed to request IRQ %d\n", dev->irq);
		goto err_wq;
	}

	ret = v4l2_device_register(d, &dev->v4l2_dev);
	if (ret)
		goto err_wq;

	dev->m2m_dev = v4l2_m2m_init(&mt6789_vdec_m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		ret = PTR_ERR(dev->m2m_dev);
		goto err_v4l2;
	}

	dev->vdev.fops = &mt6789_vdec_fops;
	dev->vdev.ioctl_ops = &mt6789_vdec_ioctl_ops;
	dev->vdev.minor = -1;
	dev->vdev.release = video_device_release_empty;
	dev->vdev.lock = &dev->dev_mutex;
	dev->vdev.v4l2_dev = &dev->v4l2_dev;
	dev->vdev.vfl_dir = VFL_DIR_M2M;
	dev->vdev.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(dev->vdev.name, MT6789_VDEC_NAME, sizeof(dev->vdev.name));
	video_set_drvdata(&dev->vdev, dev);

	pm_runtime_set_autosuspend_delay(d, 500);
	pm_runtime_use_autosuspend(d);
	pm_runtime_enable(d);

	ret = video_register_device(&dev->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(d, "failed to register video device: %d\n", ret);
		goto err_pm;
	}

	dev_info(d, "MediaTek MT6789 hardware video decoder registered as /dev/%s\n",
		 video_device_node_name(&dev->vdev));
	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(d);
	pm_runtime_disable(d);
	v4l2_m2m_release(dev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_wq:
	destroy_workqueue(dev->decode_wq);
	return ret;
}

static void mt6789_vdec_remove(struct platform_device *pdev)
{
	struct mt6789_vdec_dev *dev = platform_get_drvdata(pdev);

	video_unregister_device(&dev->vdev);
	v4l2_m2m_release(dev->m2m_dev);
	v4l2_device_unregister(&dev->v4l2_dev);
	destroy_workqueue(dev->decode_wq);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mt6789_vdec_of_match[] = {
	{ .compatible = "mediatek,mt6789-vdec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6789_vdec_of_match);

static struct platform_driver mt6789_vdec_driver = {
	.probe = mt6789_vdec_probe,
	.remove = mt6789_vdec_remove,
	.driver = {
		.name = MT6789_VDEC_NAME,
		.of_match_table = mt6789_vdec_of_match,
		.pm = &mt6789_vdec_pm_ops,
	},
};
module_platform_driver(mt6789_vdec_driver);

MODULE_DESCRIPTION("MediaTek MT6789 hardware video decoder");
MODULE_LICENSE("GPL");
