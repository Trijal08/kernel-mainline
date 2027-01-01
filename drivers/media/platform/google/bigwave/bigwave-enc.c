// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigWave video encoder
 *
 * Copyright (C) 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * A stateful encoder for AV1: pictures go in, and each comes out as a temporal
 * unit, with a sequence header in front of each key frame.
 */

#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "bigwave.h"
#include "bigwave-regs.h"

#define BIGWAVE_ENC_NAME		"bigwave-enc"
#define BIGWAVE_ENC_DEFAULT_WIDTH	1920
#define BIGWAVE_ENC_DEFAULT_HEIGHT	1080
#define BIGWAVE_ENC_DEFAULT_BITRATE	10000000
/* Lines are read a block of 64 pixels at a time */
#define BIGWAVE_ENC_STRIDE_ALIGN	64

static const struct v4l2_frmsize_stepwise bigwave_enc_frmsize = {
	.min_width = 128,
	.max_width = BIGWAVE_ENC_MAX_WIDTH,
	.step_width = 2,
	.min_height = 96,
	.max_height = BIGWAVE_ENC_MAX_WIDTH,
	.step_height = 2,
};

static const struct v4l2_event bigwave_enc_eos_event = {
	.type = V4L2_EVENT_EOS,
};

static void bigwave_enc_fill_raw_fmt(struct v4l2_pix_format_mplane *pix_mp)
{
	struct v4l2_plane_pix_format *plane = &pix_mp->plane_fmt[0];
	u32 stride;

	v4l2_apply_frmsize_constraints(&pix_mp->width, &pix_mp->height, &bigwave_enc_frmsize);
	/* No more than a single row of tiles can describe */
	pix_mp->height = min(pix_mp->height, 4096U * 2304U / pix_mp->width);
	if (pix_mp->pixelformat != V4L2_PIX_FMT_P010)
		pix_mp->pixelformat = V4L2_PIX_FMT_NV12;
	/* Samples of 10 bits take 16 */
	stride = ALIGN(pix_mp->width, BIGWAVE_ENC_STRIDE_ALIGN) *
		 (pix_mp->pixelformat == V4L2_PIX_FMT_P010 ? 2 : 1);

	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->num_planes = 1;
	plane->bytesperline = stride;
	/* It may read up to the next multiple of 8 lines */
	plane->sizeimage = stride * ALIGN(pix_mp->height, 8) * 3 / 2;
	memset(plane->reserved, 0, sizeof(plane->reserved));
}

static void bigwave_enc_fill_coded_fmt(struct bigwave_ctx *ctx,
				       struct v4l2_pix_format_mplane *pix_mp)
{
	struct v4l2_plane_pix_format *plane = &pix_mp->plane_fmt[0];
	u32 width = ctx->decoded_fmt.width, height = ctx->decoded_fmt.height;

	pix_mp->pixelformat = V4L2_PIX_FMT_AV1;
	pix_mp->width = width;
	pix_mp->height = height;
	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->num_planes = 1;
	plane->bytesperline = 0;
	plane->sizeimage = max(plane->sizeimage, ALIGN(width, 64) * ALIGN(height, 64) * 3 / 2 + SZ_64K);
	memset(plane->reserved, 0, sizeof(plane->reserved));
}

static int bigwave_enc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "bigwave", sizeof(cap->driver));
	strscpy(cap->card, BIGWAVE_ENC_NAME, sizeof(cap->card));

	return 0;
}

static int bigwave_enc_enum_framesizes(struct file *file, void *priv,
				       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
			     fsize->pixel_format != V4L2_PIX_FMT_P010 &&
			     fsize->pixel_format != V4L2_PIX_FMT_AV1))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = bigwave_enc_frmsize;

	return 0;
}

static int bigwave_enc_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	static const u32 formats[] = { V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_P010 };

	if (f->index >= ARRAY_SIZE(formats))
		return -EINVAL;

	f->pixelformat = formats[f->index];

	return 0;
}

static int bigwave_enc_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_AV1;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;

	return 0;
}

static int bigwave_enc_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	bigwave_enc_fill_raw_fmt(&f->fmt.pix_mp);

	return 0;
}

static int bigwave_enc_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	bigwave_enc_fill_coded_fmt(file_to_bigwave_ctx(file), &f->fmt.pix_mp);

	return 0;
}

static int bigwave_enc_g_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_bigwave_ctx(file)->decoded_fmt;

	return 0;
}

static int bigwave_enc_g_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_bigwave_ctx(file)->coded_fmt;

	return 0;
}

static int bigwave_enc_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;

	/* The coded size follows this one */
	if (vb2_is_busy(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return -EBUSY;

	bigwave_enc_fill_raw_fmt(&f->fmt.pix_mp);
	ctx->decoded_fmt = f->fmt.pix_mp;
	ctx->coded_fmt.plane_fmt[0].sizeimage = 0;
	bigwave_enc_fill_coded_fmt(ctx, &ctx->coded_fmt);

	return 0;
}

static int bigwave_enc_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	bigwave_enc_fill_coded_fmt(ctx, &f->fmt.pix_mp);
	ctx->coded_fmt = f->fmt.pix_mp;

	return 0;
}

static int bigwave_enc_g_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);
	struct v4l2_fract *tpf;

	if (V4L2_TYPE_IS_OUTPUT(a->type)) {
		a->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.output.timeperframe;
	} else {
		a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
		tpf = &a->parm.capture.timeperframe;
	}
	tpf->numerator = ctx->params.fps_den;
	tpf->denominator = ctx->params.fps_num;

	return 0;
}

static int bigwave_enc_s_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);
	struct v4l2_fract *tpf = V4L2_TYPE_IS_OUTPUT(a->type) ?
		&a->parm.output.timeperframe : &a->parm.capture.timeperframe;

	if (tpf->numerator && tpf->denominator) {
		ctx->params.fps_num = tpf->denominator;
		ctx->params.fps_den = tpf->numerator;
	}

	return bigwave_enc_g_parm(file, priv, a);
}

static int bigwave_enc_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int bigwave_enc_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *ec)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;

	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return 0;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &bigwave_enc_eos_event);

	if (ec->cmd == V4L2_ENC_CMD_START)
		vb2_clear_last_buffer_dequeued(&ctx->fh.m2m_ctx->cap_q_ctx.q);

	return 0;
}

static const struct v4l2_ioctl_ops bigwave_enc_ioctl_ops = {
	.vidioc_querycap = bigwave_enc_querycap,
	.vidioc_enum_framesizes = bigwave_enc_enum_framesizes,

	.vidioc_enum_fmt_vid_out = bigwave_enc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = bigwave_enc_enum_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = bigwave_enc_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = bigwave_enc_try_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = bigwave_enc_g_fmt_out,
	.vidioc_g_fmt_vid_cap_mplane = bigwave_enc_g_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = bigwave_enc_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = bigwave_enc_s_fmt_cap,
	.vidioc_g_parm = bigwave_enc_g_parm,
	.vidioc_s_parm = bigwave_enc_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_subscribe_event = bigwave_enc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = bigwave_enc_encoder_cmd,
};

static int bigwave_enc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bigwave_ctx *ctx = container_of(ctrl->handler, struct bigwave_ctx, ctrl_hdl);
	struct bigwave_enc_params *p = &ctx->params;

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		p->rc_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		p->bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY:
		p->quality = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		p->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		p->force_key = true;
		break;
	default:
		break;
	}

	return 0;
}

static const struct v4l2_ctrl_ops bigwave_enc_ctrl_ops = {
	.s_ctrl = bigwave_enc_s_ctrl,
};

static int bigwave_enc_init_ctrls(struct bigwave_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrl_hdl;
	const struct v4l2_ctrl_ops *ops = &bigwave_enc_ctrl_ops;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_BITRATE, 10000, 200000000, 1,
			  BIGWAVE_ENC_DEFAULT_BITRATE);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_CONSTANT_QUALITY, 1, 100, 1, 50);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE, 0, 1024, 1, 60);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(hdl, NULL, V4L2_CID_MPEG_VIDEO_AV1_PROFILE,
			       V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
			       ~BIT(V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN),
			       V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN);

	ret = hdl->error ?: v4l2_ctrl_handler_setup(hdl);
	if (ret) {
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	ctx->fh.ctrl_handler = hdl;

	return 0;
}

static int bigwave_enc_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				   unsigned int *num_planes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *fmt =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->decoded_fmt : &ctx->coded_fmt;
	u32 size = fmt->plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int bigwave_enc_buf_prepare(struct vb2_buffer *vb)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *fmt =
		V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ? &ctx->decoded_fmt : &ctx->coded_fmt;

	if (vb2_plane_size(vb, 0) < fmt->plane_fmt[0].sizeimage)
		return -EINVAL;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_set_plane_payload(vb, 0, fmt->plane_fmt[0].sizeimage);

	return 0;
}

static void bigwave_enc_buf_queue(struct vb2_buffer *vb)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	/* Draining with nothing more to encode: this one says so */
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->sequence_cap++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		v4l2_event_queue_fh(&ctx->fh, &bigwave_enc_eos_event);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int bigwave_enc_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;

	return 0;
}

static void bigwave_enc_return_bufs(struct vb2_queue *vq, enum vb2_buffer_state state)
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

		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int bigwave_enc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->sequence_out = 0;
		return 0;
	}

	ctx->sequence_cap = 0;
	ret = bigwave_av1_enc_init(ctx);
	if (ret)
		bigwave_enc_return_bufs(vq, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void bigwave_enc_stop_streaming(struct vb2_queue *vq)
{
	struct bigwave_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_CAPTURE(vq->type))
		bigwave_av1_enc_exit(ctx);

	bigwave_enc_return_bufs(vq, VB2_BUF_STATE_ERROR);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type) && v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &bigwave_enc_eos_event);
}

static const struct vb2_ops bigwave_enc_queue_ops = {
	.queue_setup = bigwave_enc_queue_setup,
	.buf_prepare = bigwave_enc_buf_prepare,
	.buf_queue = bigwave_enc_buf_queue,
	.buf_out_validate = bigwave_enc_buf_out_validate,
	.start_streaming = bigwave_enc_start_streaming,
	.stop_streaming = bigwave_enc_stop_streaming,
};

static int bigwave_enc_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct bigwave_ctx *ctx = priv;
	struct bigwave_dev *bw = ctx->dev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &bigwave_enc_queue_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->dma_attrs = DMA_ATTR_NO_KERNEL_MAPPING;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &bw->vdev_lock;
	src_vq->dev = bw->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	/* The headers are written by the CPU, so this one is mapped */
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &bigwave_enc_queue_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &bw->vdev_lock;
	dst_vq->dev = bw->dev;

	return vb2_queue_init(dst_vq);
}

static int bigwave_enc_open(struct file *filp)
{
	struct bigwave_dev *bw = video_drvdata(filp);
	struct bigwave_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = bw;
	ctx->is_encoder = true;
	ctx->bit_depth = 8;
	ctx->params.fps_num = 30;
	ctx->params.fps_den = 1;
	ctx->decoded_fmt.width = BIGWAVE_ENC_DEFAULT_WIDTH;
	ctx->decoded_fmt.height = BIGWAVE_ENC_DEFAULT_HEIGHT;
	bigwave_enc_fill_raw_fmt(&ctx->decoded_fmt);
	bigwave_enc_fill_coded_fmt(ctx, &ctx->coded_fmt);
	v4l2_fh_init(&ctx->fh, video_devdata(filp));

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(bw->m2m_dev, ctx, bigwave_enc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free_ctx;
	}

	ret = bigwave_enc_init_ctrls(ctx);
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

static int bigwave_enc_release(struct file *filp)
{
	struct bigwave_ctx *ctx = file_to_bigwave_ctx(filp);

	v4l2_fh_del(&ctx->fh, filp);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations bigwave_enc_fops = {
	.owner = THIS_MODULE,
	.open = bigwave_enc_open,
	.release = bigwave_enc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

void bigwave_enc_device_run(struct bigwave_ctx *ctx)
{
	struct bigwave_dev *bw = ctx->dev;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	int ret;

	v4l2_m2m_buf_copy_metadata(src, dst);

	ret = pm_runtime_resume_and_get(bw->dev);
	if (ret < 0) {
		v4l2_m2m_buf_done_and_job_finish(bw->m2m_dev, ctx->fh.m2m_ctx, VB2_BUF_STATE_ERROR);
		return;
	}

	ret = bigwave_av1_enc_run(ctx, src, dst);
	if (ret)
		bigwave_enc_job_done(ctx, false);
}

/* With the hardware done with the frame, finish it and hand it back */
void bigwave_enc_job_done(struct bigwave_ctx *ctx, bool ok)
{
	struct bigwave_dev *bw = ctx->dev;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	bool last;

	if (ok && !bigwave_av1_enc_done(ctx, dst))
		state = VB2_BUF_STATE_DONE;

	src->sequence = ctx->sequence_out++;
	dst->sequence = ctx->sequence_cap++;
	last = v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src);
	if (last) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
	}

	pm_runtime_put_autosuspend(bw->dev);

	v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_buf_done(src, state);
	/* User space may stop at the event, so the last frame has to be there */
	if (last)
		v4l2_event_queue_fh(&ctx->fh, &bigwave_enc_eos_event);

	v4l2_m2m_job_finish(bw->m2m_dev, ctx->fh.m2m_ctx);
}

int bigwave_enc_register(struct bigwave_dev *bw)
{
	struct video_device *vdev = &bw->enc_vdev;
	int ret;

	vdev->lock = &bw->vdev_lock;
	vdev->v4l2_dev = &bw->v4l2_dev;
	vdev->fops = &bigwave_enc_fops;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	vdev->ioctl_ops = &bigwave_enc_ioctl_ops;
	strscpy(vdev->name, BIGWAVE_ENC_NAME, sizeof(vdev->name));
	video_set_drvdata(vdev, bw);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		dev_err(bw->dev, "Failed to register the encoder\n");

	return ret;
}

void bigwave_enc_unregister(struct bigwave_dev *bw)
{
	video_unregister_device(&bw->enc_vdev);
}
