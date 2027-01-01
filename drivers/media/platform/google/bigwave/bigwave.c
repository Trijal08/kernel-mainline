// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigWave video decoder
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * A stateless decoder and a stateful encoder for AV1, found in Google GS301 and
 * GS401 SoCs.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <media/v4l2-common.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "bigwave.h"
#include "bigwave-regs.h"

#define BIGWAVE_NAME			"bigwave"
#define BIGWAVE_TIMEOUT_MS		1000
#define BIGWAVE_AUTOSUSPEND_MS		100

/*
 * The rate of frames is not known here. This is enough for most of them, and if
 * frames begin to pile up, the clock goes as fast as it can.
 */
#define BIGWAVE_FRAME_RATE		60

/* A single block more than this, and it never finishes */
static const struct v4l2_frmsize_stepwise bigwave_frmsize = {
	.min_width = 64,
	.max_width = 8192,
	.step_width = 64,
	.min_height = 64,
	.max_height = 8192,
	.step_height = 16,
};

/*
 * GS301's rates by how many pixels a second they decode, and what the decoder
 * reads and writes at each on average and at most, in kB/s. These are
 * downstream's numbers. Memory has to keep up, or the decoder waits for it.
 */
static const struct bigwave_perf gs301_perf[] = {
	{  62668800, 166000000,   770000,   380000 },
	{ 125337600, 310000000,  1540000,  1550000 },
	{ 265420800, 465000000,  5700000,  5700000 },
	{ U32_MAX,   711000000, 17880000, 17880000 },
};

static const struct bigwave_variant gs301_variant = {
	.perf = gs301_perf,
	.num_perf = ARRAY_SIZE(gs301_perf),
};

static const struct bigwave_perf *bigwave_perf(struct bigwave_dev *bw, u64 load)
{
	const struct bigwave_variant *v = bw->variant;
	unsigned int i;

	for (i = 0; i < v->num_perf - 1; i++)
		if (load <= v->perf[i].pixels)
			break;
	return &v->perf[i];
}

static void bigwave_set_rate(struct bigwave_dev *bw, u64 load)
{
	if (clk_set_rate(bw->clk, bigwave_perf(bw, load)->rate))
		dev_warn_once(bw->dev, "Failed to set the clock rate\n");
}

static void bigwave_set_bandwidth(struct bigwave_dev *bw, u64 load)
{
	u32 avg = 0, peak = 0;

	if (load) {
		avg = bigwave_perf(bw, load)->avg;
		peak = bigwave_perf(bw, load)->peak;
	}

	if (avg == bw->memory_bw)
		return;

	if (icc_set_bw(bw->memory, avg, peak))
		dev_warn_once(bw->dev, "Failed to ask for memory bandwidth\n");
	else
		bw->memory_bw = avg;
}

void bigwave_start(struct bigwave_ctx *ctx, const u32 *regs, u32 pixels)
{
	struct bigwave_dev *bw = ctx->dev;
	int i;

	if (v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) > 1)
		bigwave_set_rate(bw, U64_MAX);
	else
		bigwave_set_rate(bw, (u64)pixels * BIGWAVE_FRAME_RATE);
	bigwave_set_bandwidth(bw, (u64)pixels * BIGWAVE_FRAME_RATE);
	schedule_delayed_work(&bw->watchdog_work, msecs_to_jiffies(BIGWAVE_TIMEOUT_MS));

	/* The register with the status also starts it, so that comes last */
	for (i = 0; i < BIGWAVE_NUM_REGS; i++)
		if (i != BIGWAVE_REG_STATUS / 4)
			writel_relaxed(regs[i], bw->regs + i * 4);

	writel(regs[BIGWAVE_REG_STATUS / 4] | BIGWAVE_STATUS_ENABLE,
	       bw->regs + BIGWAVE_REG_STATUS);
}

int bigwave_alloc(struct bigwave_dev *bw, struct bigwave_buf *buf, size_t size,
		  unsigned long attrs)
{
	size = PAGE_ALIGN(size);
	if (buf->cpu && buf->size >= size)
		return 0;

	if (buf->cpu)
		dma_free_attrs(bw->dev, buf->size, buf->cpu, buf->dma, buf->attrs);

	buf->attrs = attrs;
	buf->size = size;
	buf->cpu = dma_alloc_attrs(bw->dev, size, &buf->dma, GFP_KERNEL, attrs);

	return buf->cpu ? 0 : -ENOMEM;
}

void bigwave_free(struct bigwave_dev *bw, struct bigwave_buf *buf)
{
	if (buf->cpu)
		dma_free_attrs(bw->dev, buf->size, buf->cpu, buf->dma, buf->attrs);
	buf->cpu = NULL;
}

static u32 bigwave_decoded_fourcc(const struct bigwave_ctx *ctx)
{
	return ctx->bit_depth > 8 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
}

static void bigwave_fill_coded_fmt(struct v4l2_pix_format_mplane *pix_mp)
{
	struct v4l2_plane_pix_format *plane = &pix_mp->plane_fmt[0];

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height, &bigwave_frmsize);
	pix_mp->pixelformat = V4L2_PIX_FMT_AV1_FRAME;
	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->num_planes = 1;
	plane->bytesperline = 0;
	if (!plane->sizeimage)
		plane->sizeimage = pix_mp->width * pix_mp->height * 3 / 2;
}

/*
 * The hardware cannot be told where a line begins. They follow each other at
 * their width, rounded up to what the steps above are.
 */
static void bigwave_fill_decoded_fmt(const struct bigwave_ctx *ctx,
				     struct v4l2_pix_format_mplane *pix_mp)
{
	v4l2_fill_pixfmt_mp(pix_mp, bigwave_decoded_fourcc(ctx),
			    ctx->coded_fmt.width, ctx->coded_fmt.height);
	pix_mp->field = V4L2_FIELD_NONE;
}

static void bigwave_reset_decoded_fmt(struct bigwave_ctx *ctx)
{
	memset(&ctx->decoded_fmt, 0, sizeof(ctx->decoded_fmt));
	bigwave_fill_decoded_fmt(ctx, &ctx->decoded_fmt);
	ctx->decoded_fmt.colorspace = ctx->coded_fmt.colorspace;
	ctx->decoded_fmt.xfer_func = ctx->coded_fmt.xfer_func;
	ctx->decoded_fmt.ycbcr_enc = ctx->coded_fmt.ycbcr_enc;
	ctx->decoded_fmt.quantization = ctx->coded_fmt.quantization;
}

static int bigwave_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, BIGWAVE_NAME, sizeof(cap->driver));
	strscpy(cap->card, BIGWAVE_NAME, sizeof(cap->card));

	return 0;
}

static int bigwave_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || fsize->pixel_format != V4L2_PIX_FMT_AV1_FRAME)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width = 1;
	fsize->stepwise.max_width = bigwave_frmsize.max_width;
	fsize->stepwise.step_width = 1;
	fsize->stepwise.min_height = 1;
	fsize->stepwise.max_height = bigwave_frmsize.max_height;
	fsize->stepwise.step_height = 1;

	return 0;
}

static int bigwave_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_AV1_FRAME;

	return 0;
}

static int bigwave_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = bigwave_decoded_fourcc(file_to_bigwave_ctx(file));

	return 0;
}

static int bigwave_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	bigwave_fill_coded_fmt(&f->fmt.pix_mp);

	return 0;
}

static int bigwave_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	bigwave_fill_decoded_fmt(file_to_bigwave_ctx(file), &f->fmt.pix_mp);

	return 0;
}

static int bigwave_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_bigwave_ctx(file)->coded_fmt;

	return 0;
}

static int bigwave_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_bigwave_ctx(file)->decoded_fmt;

	return 0;
}

static int bigwave_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	/* The other queue takes its size from this one */
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return -EBUSY;

	bigwave_fill_coded_fmt(&f->fmt.pix_mp);
	ctx->coded_fmt = f->fmt.pix_mp;
	bigwave_reset_decoded_fmt(ctx);

	return 0;
}

static int bigwave_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	bigwave_fill_decoded_fmt(ctx, &f->fmt.pix_mp);
	ctx->decoded_fmt = f->fmt.pix_mp;

	return 0;
}

static const struct v4l2_ioctl_ops bigwave_ioctl_ops = {
	.vidioc_querycap = bigwave_querycap,
	.vidioc_enum_framesizes = bigwave_enum_framesizes,

	.vidioc_enum_fmt_vid_out = bigwave_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = bigwave_enum_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = bigwave_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = bigwave_try_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = bigwave_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = bigwave_g_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = bigwave_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = bigwave_s_fmt_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,
};

static int bigwave_try_ctrl(struct v4l2_ctrl *ctrl)
{
	const struct v4l2_ctrl_av1_sequence *sequence;

	if (ctrl->id != V4L2_CID_STATELESS_AV1_SEQUENCE)
		return 0;

	/* Only the main profile, which is 4:2:0 and monochrome */
	sequence = ctrl->p_new.p_av1_sequence;
	if (sequence->seq_profile ||
	    (sequence->bit_depth != 8 && sequence->bit_depth != 10) ||
	    sequence->order_hint_bits > 8)
		return -EINVAL;

	return 0;
}

static int bigwave_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bigwave_ctx *ctx = container_of(ctrl->handler, struct bigwave_ctx, ctrl_hdl);
	int bit_depth;

	if (ctrl->id != V4L2_CID_STATELESS_AV1_SEQUENCE)
		return 0;

	bit_depth = ctrl->p_new.p_av1_sequence->bit_depth;
	if (bit_depth == ctx->bit_depth)
		return 0;

	/* This changes the format of what is decoded */
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ctx->bit_depth = bit_depth;
	bigwave_reset_decoded_fmt(ctx);

	return 0;
}

static const struct v4l2_ctrl_ops bigwave_ctrl_ops = {
	.try_ctrl = bigwave_try_ctrl,
	.s_ctrl = bigwave_s_ctrl,
};

static const struct v4l2_ctrl_config bigwave_ctrls[] = {
	{
		.id = V4L2_CID_STATELESS_AV1_SEQUENCE,
		.ops = &bigwave_ctrl_ops,
	},
	{
		.id = V4L2_CID_STATELESS_AV1_FRAME,
	},
	{
		.id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY,
		.dims = { V4L2_AV1_MAX_TILE_COUNT },
	},
	{
		.id = V4L2_CID_STATELESS_AV1_FILM_GRAIN,
	},
};

static int bigwave_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *fmt =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->coded_fmt : &ctx->decoded_fmt;
	u32 size = fmt->plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int bigwave_buf_prepare(struct vb2_buffer *vb)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size;

	/* How much there is of the stream is checked along with the tiles */
	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return 0;

	size = ctx->decoded_fmt.plane_fmt[0].sizeimage;
	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, size);

	return 0;
}

static void bigwave_buf_queue(struct vb2_buffer *vb)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int bigwave_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;

	return 0;
}

static void bigwave_buf_request_complete(struct vb2_buffer *vb)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_hdl);
}

static void bigwave_return_bufs(struct vb2_queue *vq, enum vb2_buffer_state state)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			return;

		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->ctrl_hdl);
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int bigwave_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	if (V4L2_TYPE_IS_CAPTURE(vq->type))
		return 0;

	ret = bigwave_av1_init(ctx);
	if (ret)
		bigwave_return_bufs(vq, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void bigwave_stop_streaming(struct vb2_queue *vq)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		bigwave_av1_exit(ctx);

	bigwave_return_bufs(vq, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops bigwave_queue_ops = {
	.queue_setup = bigwave_queue_setup,
	.buf_prepare = bigwave_buf_prepare,
	.buf_queue = bigwave_buf_queue,
	.buf_out_validate = bigwave_buf_out_validate,
	.buf_request_complete = bigwave_buf_request_complete,
	.start_streaming = bigwave_start_streaming,
	.stop_streaming = bigwave_stop_streaming,
};

static int bigwave_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct bigwave_ctx *ctx = priv;
	struct bigwave_dev *bw = ctx->dev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &bigwave_queue_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->dma_attrs = DMA_ATTR_NO_KERNEL_MAPPING;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &bw->vdev_lock;
	src_vq->dev = bw->dev;
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &bigwave_queue_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	/* Decoded frames are read back as references */
	dst_vq->bidirectional = 1;
	dst_vq->allow_cache_hints = 1;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &bw->vdev_lock;
	dst_vq->dev = bw->dev;

	return vb2_queue_init(dst_vq);
}

static int bigwave_request_validate(struct media_request *req)
{
	unsigned int count = vb2_request_buffer_cnt(req);

	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;

	return vb2_request_validate(req);
}

static const struct media_device_ops bigwave_media_ops = {
	.req_validate = bigwave_request_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static void bigwave_job_finish(struct bigwave_ctx *ctx, enum vb2_buffer_state state)
{
	struct bigwave_dev *bw = ctx->dev;

	pm_runtime_put_autosuspend(bw->dev);
	v4l2_m2m_buf_done_and_job_finish(bw->m2m_dev, ctx->fh.m2m_ctx, state);
}

static void bigwave_device_run(void *priv)
{
	struct bigwave_ctx *ctx = priv;
	struct bigwave_dev *bw = ctx->dev;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *req;
	int ret;

	if (ctx->is_encoder) {
		bigwave_enc_device_run(ctx);
		return;
	}

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	req = src->vb2_buf.req_obj.req;

	v4l2_m2m_buf_copy_metadata(src, dst);

	ret = pm_runtime_resume_and_get(bw->dev);
	if (ret < 0) {
		v4l2_ctrl_request_complete(req, &ctx->ctrl_hdl);
		v4l2_m2m_buf_done_and_job_finish(bw->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		return;
	}

	ret = v4l2_ctrl_request_setup(req, &ctx->ctrl_hdl);
	if (!ret)
		ret = bigwave_av1_run(ctx);
	v4l2_ctrl_request_complete(req, &ctx->ctrl_hdl);

	if (ret)
		bigwave_job_finish(ctx, VB2_BUF_STATE_ERROR);
}

static const struct v4l2_m2m_ops bigwave_m2m_ops = {
	.device_run = bigwave_device_run,
};

static void bigwave_stop(struct bigwave_dev *bw, u32 status)
{
	status &= ~(BIGWAVE_STATUS_ENABLE | BIGWAVE_STATUS_IRQ_MASK |
		    BIGWAVE_STATUS_DECODE | BIGWAVE_STATUS_CODING_MODE);
	writel(status, bw->regs + BIGWAVE_REG_STATUS);
}

static irqreturn_t bigwave_irq(int irq, void *data)
{
	struct bigwave_dev *bw = data;
	struct bigwave_ctx *ctx;
	u32 status;

	status = readl(bw->regs + BIGWAVE_REG_STATUS);
	if (!(status & BIGWAVE_STATUS_IRQ_MASK))
		return IRQ_NONE;

	bigwave_stop(bw, status);

	/* If the watchdog was faster, it has finished the job */
	if (!cancel_delayed_work(&bw->watchdog_work))
		return IRQ_HANDLED;

	ctx = v4l2_m2m_get_curr_priv(bw->m2m_dev);
	/* An encoded frame still needs its headers finished, which may take a while */
	if (ctx->is_encoder) {
		bw->irq_status = status;
		return IRQ_WAKE_THREAD;
	}

	if (status & BIGWAVE_STATUS_FRAME_READY) {
		bigwave_job_finish(ctx, VB2_BUF_STATE_DONE);
	} else {
		dev_err_ratelimited(bw->dev, "Failed to decode a frame, status %#x\n", status);
		bigwave_job_finish(ctx, VB2_BUF_STATE_ERROR);
	}

	return IRQ_HANDLED;
}

static irqreturn_t bigwave_irq_thread(int irq, void *data)
{
	struct bigwave_dev *bw = data;
	struct bigwave_ctx *ctx = v4l2_m2m_get_curr_priv(bw->m2m_dev);
	bool ok = bw->irq_status & BIGWAVE_STATUS_FRAME_READY;

	if (!ok)
		dev_err_ratelimited(bw->dev, "Failed to encode a frame, status %#x\n",
				    bw->irq_status);
	bigwave_enc_job_done(ctx, ok);

	return IRQ_HANDLED;
}

static void bigwave_watchdog(struct work_struct *work)
{
	struct bigwave_dev *bw = container_of(to_delayed_work(work), struct bigwave_dev,
					      watchdog_work);
	struct bigwave_ctx *ctx = v4l2_m2m_get_curr_priv(bw->m2m_dev);

	if (!ctx)
		return;

	dev_err(bw->dev, "Timed out on a frame\n");
	bigwave_stop(bw, readl(bw->regs + BIGWAVE_REG_STATUS));
	if (ctx->is_encoder)
		bigwave_enc_job_done(ctx, false);
	else
		bigwave_job_finish(ctx, VB2_BUF_STATE_ERROR);
}

static int bigwave_init_ctrls(struct bigwave_ctx *ctx)
{
	int i, ret;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, ARRAY_SIZE(bigwave_ctrls));
	for (i = 0; i < ARRAY_SIZE(bigwave_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &bigwave_ctrls[i], NULL);

	ret = ctx->ctrl_hdl.error ?: v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	if (ret) {
		v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
		return ret;
	}

	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	return 0;
}

static int bigwave_open(struct file *filp)
{
	struct bigwave_dev *bw = video_drvdata(filp);
	struct bigwave_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = bw;
	ctx->bit_depth = 8;
	bigwave_fill_coded_fmt(&ctx->coded_fmt);
	bigwave_reset_decoded_fmt(ctx);
	v4l2_fh_init(&ctx->fh, video_devdata(filp));

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(bw->m2m_dev, ctx, bigwave_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free_ctx;
	}

	ret = bigwave_init_ctrls(ctx);
	if (ret)
		goto err_release_m2m_ctx;

	v4l2_fh_add(&ctx->fh, filp);

	return 0;

err_release_m2m_ctx:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
err_free_ctx:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int bigwave_release(struct file *filp)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(filp);

	v4l2_fh_del(&ctx->fh, filp);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations bigwave_fops = {
	.owner = THIS_MODULE,
	.open = bigwave_open,
	.release = bigwave_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int bigwave_v4l2_init(struct bigwave_dev *bw)
{
	struct video_device *vdev = &bw->vdev;
	int ret;

	ret = v4l2_device_register(bw->dev, &bw->v4l2_dev);
	if (ret)
		return ret;

	bw->m2m_dev = v4l2_m2m_init(&bigwave_m2m_ops);
	if (IS_ERR(bw->m2m_dev)) {
		ret = PTR_ERR(bw->m2m_dev);
		goto err_unregister_v4l2;
	}

	bw->mdev.dev = bw->dev;
	strscpy(bw->mdev.model, BIGWAVE_NAME, sizeof(bw->mdev.model));
	media_device_init(&bw->mdev);
	bw->mdev.ops = &bigwave_media_ops;
	bw->v4l2_dev.mdev = &bw->mdev;

	vdev->lock = &bw->vdev_lock;
	vdev->v4l2_dev = &bw->v4l2_dev;
	vdev->fops = &bigwave_fops;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	vdev->ioctl_ops = &bigwave_ioctl_ops;
	strscpy(vdev->name, BIGWAVE_NAME, sizeof(vdev->name));
	video_set_drvdata(vdev, bw);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_cleanup_mc;

	ret = v4l2_m2m_register_media_controller(bw->m2m_dev, vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_unregister_vdev;

	ret = bigwave_enc_register(bw);
	if (ret)
		goto err_unregister_mc;

	ret = media_device_register(&bw->mdev);
	if (ret)
		goto err_unregister_enc;

	return 0;

err_unregister_enc:
	bigwave_enc_unregister(bw);
err_unregister_mc:
	v4l2_m2m_unregister_media_controller(bw->m2m_dev);
err_unregister_vdev:
	video_unregister_device(vdev);
err_cleanup_mc:
	media_device_cleanup(&bw->mdev);
	v4l2_m2m_release(bw->m2m_dev);
err_unregister_v4l2:
	v4l2_device_unregister(&bw->v4l2_dev);
	return ret;
}

static int bigwave_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bigwave_dev *bw;
	int irq, ret;

	bw = devm_kzalloc_obj(dev, *bw);
	if (!bw)
		return -ENOMEM;

	platform_set_drvdata(pdev, bw);
	bw->dev = dev;
	bw->variant = device_get_match_data(dev);
	INIT_DELAYED_WORK(&bw->watchdog_work, bigwave_watchdog);

	ret = devm_mutex_init(dev, &bw->vdev_lock);
	if (ret)
		return ret;

	bw->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bw->regs))
		return PTR_ERR(bw->regs);

	bw->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(bw->clk))
		return dev_err_probe(dev, PTR_ERR(bw->clk), "Failed to get the clock\n");

	bw->memory = devm_of_icc_get(dev, "memory");
	if (IS_ERR(bw->memory))
		return dev_err_probe(dev, PTR_ERR(bw->memory), "Failed to get the memory path\n");

	/* One table only has the lower half of the addresses */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set the DMA mask\n");

	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(dev, irq, bigwave_irq, bigwave_irq_thread,
					IRQF_ONESHOT, dev_name(dev), bw);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request the interrupt\n");

	pm_runtime_set_autosuspend_delay(dev, BIGWAVE_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = bigwave_v4l2_init(bw);
	if (ret) {
		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);
		return dev_err_probe(dev, ret, "Failed to register the decoder\n");
	}

	return 0;
}

static void bigwave_remove(struct platform_device *pdev)
{
	struct bigwave_dev *bw = platform_get_drvdata(pdev);

	media_device_unregister(&bw->mdev);
	bigwave_enc_unregister(bw);
	v4l2_m2m_unregister_media_controller(bw->m2m_dev);
	video_unregister_device(&bw->vdev);
	cancel_delayed_work_sync(&bw->watchdog_work);
	media_device_cleanup(&bw->mdev);
	v4l2_m2m_release(bw->m2m_dev);
	v4l2_device_unregister(&bw->v4l2_dev);

	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_force_suspend(&pdev->dev);
}

static int bigwave_runtime_suspend(struct device *dev)
{
	struct bigwave_dev *bw = dev_get_drvdata(dev);

	bigwave_set_rate(bw, 0);
	bigwave_set_bandwidth(bw, 0);
	clk_disable_unprepare(bw->clk);

	return 0;
}

static int bigwave_runtime_resume(struct device *dev)
{
	struct bigwave_dev *bw = dev_get_drvdata(dev);

	return clk_prepare_enable(bw->clk);
}

static int bigwave_suspend(struct device *dev)
{
	struct bigwave_dev *bw = dev_get_drvdata(dev);

	v4l2_m2m_suspend(bw->m2m_dev);

	return pm_runtime_force_suspend(dev);
}

static int bigwave_resume(struct device *dev)
{
	struct bigwave_dev *bw = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	v4l2_m2m_resume(bw->m2m_dev);

	return 0;
}

static const struct dev_pm_ops bigwave_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(bigwave_suspend, bigwave_resume)
	RUNTIME_PM_OPS(bigwave_runtime_suspend, bigwave_runtime_resume, NULL)
};

static const struct of_device_id bigwave_of_match[] = {
	{ .compatible = "google,gs301-bigwave", .data = &gs301_variant },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bigwave_of_match);

static struct platform_driver bigwave_driver = {
	.probe = bigwave_probe,
	.remove = bigwave_remove,
	.driver = {
		.name = BIGWAVE_NAME,
		.of_match_table = bigwave_of_match,
		.pm = pm_ptr(&bigwave_pm_ops),
	},
};
module_platform_driver(bigwave_driver);

MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_DESCRIPTION("Google BigWave video codec driver");
MODULE_LICENSE("GPL");
