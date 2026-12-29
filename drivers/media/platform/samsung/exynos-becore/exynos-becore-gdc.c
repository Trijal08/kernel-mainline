// SPDX-License-Identifier: GPL-2.0-only
/*
 * The camera back end's GDC: a geometric distortion correction memory-to-memory
 * device
 *
 * The GDC warps a YUV 4:2:0 frame through a grid of 65 x 65 vertex
 * displacements, interpolating between them. It is programmed like the back
 * end's other processors: registers directly, and the grid through its command
 * queue, which streams it into two data ports before the frame is released.
 *
 * It is part of the back end rather than a device of its own because it is
 * one in the hardware: its System MMU is also the one RGBP's command loader
 * reads through, so its buffers have to live in the back end's IOMMU domain,
 * and its power domain is one the back end already holds.
 *
 * Structured after the DW100 dewarper driver.
 */

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include <uapi/linux/exynos-gdc.h>

#include "exynos-becore-gdc.h"

#define DRV_NAME "exynos-gdc"

#define GDC_MIN_W		128u
#define GDC_MIN_H		128u
#define GDC_MAX_W		4096u
#define GDC_MAX_H		3072u
#define GDC_DEF_W		1920u
#define GDC_DEF_H		1440u

/* The rows of the back end's pictures, which are what the GDC warps */
#define GDC_STRIDE_ALIGN	64

#define GDC_RESET_TIMEOUT_US	60000

/* Much longer than any frame takes */
#define GDC_FRAME_TIMEOUT_MS	1000

/* Both axes' grids, one header for every sixteen words */
#define GDC_PROG_HEADERS	(2 * GDC_GRID_WORDS / GDC_CMDQ_HDR_WORDS)
#define GDC_PROG_HDR_BYTES	(GDC_PROG_HEADERS * 4 * sizeof(u32))
#define GDC_PROG_BYTES		(GDC_PROG_HDR_BYTES + 2 * GDC_GRID_WORDS * sizeof(u32))

enum {
	GDC_QUEUE_SRC = 0,
	GDC_QUEUE_DST = 1,
};

struct gdc_device {
	struct device			*dev;
	struct v4l2_m2m_dev		*m2m_dev;
	struct v4l2_device		v4l2_dev;
	struct video_device		vfd;
	struct media_device		mdev;
	/* Video device lock */
	struct mutex			vfd_mutex;
	void __iomem			*mmio;
	phys_addr_t			mmio_phys;
	struct clk			*clk;
	int				irq;
	u32				irq_status;
	/* Queues that stream, each of them holds the power */
	struct mutex			power_lock;	/* setup for the first user */
	atomic_t			users;
	/* Ends a frame for which no interrupt comes */
	struct delayed_work		watchdog;
	/* The last reset failed, so the block may still use old buffers */
	bool				broken;
};

struct gdc_fmt {
	u32 fourcc;
	u32 reg_format;
	unsigned int max_sample;
};

struct gdc_q_data {
	struct v4l2_pix_format_mplane	pix_fmt;
	unsigned int			sequence;
	const struct gdc_fmt		*fmt;
};

struct gdc_ctx {
	struct v4l2_fh			fh;
	struct gdc_device		*gdc;
	struct v4l2_ctrl_handler	hdl;
	struct v4l2_ctrl		*map;
	/* per context m2m queue lock */
	struct mutex			vq_mutex;

	/* The command queue program that streams the grid in */
	u32				*prog;
	dma_addr_t			prog_dma;
	/* The last vertex, which the queue leaves over: X and Y */
	u32				last_vertex[2];
	bool				prog_dirty;

	struct gdc_q_data		q_data[2];
};

static const struct v4l2_frmsize_stepwise gdc_frmsize_stepwise = {
	.min_width = GDC_MIN_W,
	.min_height = GDC_MIN_H,
	.max_width = GDC_MAX_W,
	.max_height = GDC_MAX_H,
	.step_width = 2,
	.step_height = 2,
};

/* The chroma pair is warped as a pair, so its order does not matter */
static const struct gdc_fmt formats[] = {
	{ V4L2_PIX_FMT_NV12, GDC_DMA_FORMAT_YUV420_8BIT, 0xff },
	{ V4L2_PIX_FMT_NV21, GDC_DMA_FORMAT_YUV420_8BIT, 0xff },
	{ V4L2_PIX_FMT_NV12M, GDC_DMA_FORMAT_YUV420_8BIT, 0xff },
	{ V4L2_PIX_FMT_NV21M, GDC_DMA_FORMAT_YUV420_8BIT, 0xff },
	{ V4L2_PIX_FMT_P010, GDC_DMA_FORMAT_YUV420_16BIT, 0x3ff },
};

static const struct gdc_fmt *gdc_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(formats); i++)
		if (formats[i].fourcc == fourcc)
			return &formats[i];

	return NULL;
}

static inline void gdc_write(struct gdc_device *gdc, u32 reg, u32 val)
{
	writel(val, gdc->mmio + reg);
}

static inline u32 gdc_read(struct gdc_device *gdc, u32 reg)
{
	return readl(gdc->mmio + reg);
}

static inline struct gdc_ctx *gdc_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct gdc_ctx, fh);
}

static struct gdc_q_data *gdc_get_q_data(struct gdc_ctx *ctx,
					 enum v4l2_buf_type type)
{
	return &ctx->q_data[V4L2_TYPE_IS_OUTPUT(type) ? GDC_QUEUE_SRC :
							 GDC_QUEUE_DST];
}

/* ------------------------------------------------------------------------
 * The grid
 */

/*
 * Turn a displacement in UQ12.4 pixels into the hardware's unit, 1/65536 of a
 * cell's width -- and a cell is a 64th of the frame's width, on both axes.
 */
static u32 gdc_grid_word(s16 q4, unsigned int width)
{
	s64 cells = (s64)q4 * GDC_CORE_GRID_CELLS_X << GDC_GRID_UNIT_SHIFT;

	return (u32)(s32)div_s64(cells, (s64)width * 16);
}

/*
 * The command queue program: every header streams sixteen words into a grid
 * port, X's whole grid and then Y's, from the payload that follows them. That
 * is every vertex but the last, which is written once the queue is done.
 */
static void gdc_build_program(struct gdc_ctx *ctx)
{
	struct gdc_device *gdc = ctx->gdc;
	unsigned int width = ctx->q_data[GDC_QUEUE_DST].pix_fmt.width;
	const u32 *map = ctx->map->p_cur.p_u32;
	u32 *hdr = ctx->prog;
	u32 *payload = ctx->prog + GDC_PROG_HDR_BYTES / sizeof(u32);
	dma_addr_t payload_dma = ctx->prog_dma + GDC_PROG_HDR_BYTES;
	unsigned int axis, i;

	for (axis = 0; axis < 2; axis++) {
		u32 port = gdc->mmio_phys + (axis ? GDC_GRID_Y_PORT : GDC_GRID_X_PORT);
		unsigned int shift = axis ? 16 : 0;

		for (i = 0; i < GDC_GRID_WORDS; i++)
			*payload++ = gdc_grid_word((s16)(map[i] >> shift), width);
		ctx->last_vertex[axis] = gdc_grid_word((s16)(map[i] >> shift), width);

		for (i = 0; i < GDC_GRID_WORDS; i += GDC_CMDQ_HDR_WORDS) {
			*hdr++ = GDC_CMDQ_HDR_STREAM;
			*hdr++ = lower_32_bits(payload_dma);
			*hdr++ = port;
			*hdr++ = GDC_CMDQ_HDR_TYPE_MAP;
			payload_dma += GDC_CMDQ_HDR_WORDS * sizeof(u32);
		}
	}

	ctx->prog_dirty = false;
}

static int gdc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gdc_ctx *ctx = container_of(ctrl->handler, struct gdc_ctx, hdl);

	if (ctrl->id == V4L2_CID_EXYNOS_GDC_DISPLACEMENT_MAP)
		ctx->prog_dirty = true;

	return 0;
}

static const struct v4l2_ctrl_ops gdc_ctrl_ops = {
	.s_ctrl = gdc_s_ctrl,
};

static const struct v4l2_ctrl_config gdc_map_ctrl = {
	.ops = &gdc_ctrl_ops,
	.id = V4L2_CID_EXYNOS_GDC_DISPLACEMENT_MAP,
	.name = "Displacement Vertex Map",
	.type = V4L2_CTRL_TYPE_U32,
	.min = 0x00000000,
	.max = 0xffffffff,
	.step = 1,
	.def = 0,
	.dims = { GDC_GRID_VERTICES, GDC_GRID_VERTICES },
};

static int gdc_power_on(struct gdc_device *gdc);
static void gdc_power_off(struct gdc_device *gdc);

/* ------------------------------------------------------------------------
 * Queues
 */

static int gdc_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *format;
	unsigned int i;

	format = &gdc_get_q_data(ctx, vq->type)->pix_fmt;

	if (*nplanes) {
		if (*nplanes != format->num_planes)
			return -EINVAL;

		for (i = 0; i < *nplanes; ++i)
			if (sizes[i] < format->plane_fmt[i].sizeimage)
				return -EINVAL;

		return 0;
	}

	*nplanes = format->num_planes;
	for (i = 0; i < format->num_planes; ++i)
		sizes[i] = format->plane_fmt[i].sizeimage;

	return 0;
}

static int gdc_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;

	return 0;
}

static int gdc_buf_prepare(struct vb2_buffer *vb)
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix_fmt =
		&gdc_get_q_data(ctx, vb->vb2_queue->type)->pix_fmt;
	unsigned int i;

	for (i = 0; i < pix_fmt->num_planes; i++) {
		unsigned long size = pix_fmt->plane_fmt[i].sizeimage;

		if (vb2_plane_size(vb, i) < size) {
			dev_dbg(ctx->gdc->dev, "buffer too small (%lu < %lu)\n",
				vb2_plane_size(vb, i), size);
			return -EINVAL;
		}

		vb2_set_plane_payload(vb, i, size);
	}

	return 0;
}

static void gdc_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct gdc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void gdc_buf_request_complete(struct vb2_buffer *vb)
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->hdl);
}

static void gdc_return_all_buffers(struct vb2_queue *q,
				   enum vb2_buffer_state state)
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			return;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int gdc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(q);
	int ret;

	gdc_get_q_data(ctx, q->type)->sequence = 0;

	/* The grid is in a frame width's units */
	ctx->prog_dirty = true;

	ret = gdc_power_on(ctx->gdc);
	if (ret) {
		gdc_return_all_buffers(q, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	return 0;
}

static void gdc_stop_streaming(struct vb2_queue *q)
{
	struct gdc_ctx *ctx = vb2_get_drv_priv(q);

	gdc_return_all_buffers(q, VB2_BUF_STATE_ERROR);
	gdc_power_off(ctx->gdc);
}

static const struct vb2_ops gdc_qops = {
	.queue_setup		= gdc_queue_setup,
	.buf_out_validate	= gdc_buf_out_validate,
	.buf_prepare		= gdc_buf_prepare,
	.buf_queue		= gdc_buf_queue,
	.start_streaming	= gdc_start_streaming,
	.stop_streaming		= gdc_stop_streaming,
	.buf_request_complete	= gdc_buf_request_complete,
};

static int gdc_m2m_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct gdc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &gdc_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vq_mutex;
	src_vq->dev = ctx->gdc->dev;
	src_vq->supports_requests = true;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &gdc_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vq_mutex;
	dst_vq->dev = ctx->gdc->dev;

	return vb2_queue_init(dst_vq);
}

/* ------------------------------------------------------------------------
 * File and ioctl operations
 */

static void gdc_init_pix_fmt(struct v4l2_pix_format_mplane *pix_fmt)
{
	pix_fmt->field = V4L2_FIELD_NONE;
	pix_fmt->colorspace = V4L2_COLORSPACE_REC709;
	pix_fmt->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(pix_fmt->colorspace);
	pix_fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix_fmt->colorspace);
	pix_fmt->quantization =
		V4L2_MAP_QUANTIZATION_DEFAULT(false, pix_fmt->colorspace,
					      pix_fmt->ycbcr_enc);
	v4l2_fill_pixfmt_mp_aligned(pix_fmt, formats[0].fourcc, GDC_DEF_W,
				    GDC_DEF_H, GDC_STRIDE_ALIGN);
}

static int gdc_open(struct file *file)
{
	struct gdc_device *gdc = video_drvdata(file);
	struct gdc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->prog = dma_alloc_coherent(gdc->dev, GDC_PROG_BYTES,
				       &ctx->prog_dma, GFP_KERNEL);
	if (!ctx->prog) {
		ret = -ENOMEM;
		goto err_free;
	}

	mutex_init(&ctx->vq_mutex);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->gdc = gdc;

	ctx->q_data[GDC_QUEUE_SRC].fmt = &formats[0];
	gdc_init_pix_fmt(&ctx->q_data[GDC_QUEUE_SRC].pix_fmt);
	ctx->q_data[GDC_QUEUE_DST] = ctx->q_data[GDC_QUEUE_SRC];

	v4l2_ctrl_handler_init(&ctx->hdl, 1);
	ctx->map = v4l2_ctrl_new_custom(&ctx->hdl, &gdc_map_ctrl, NULL);
	if (ctx->hdl.error) {
		ret = ctx->hdl.error;
		goto err_ctrls;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;
	ctx->prog_dirty = true;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(gdc->m2m_dev, ctx,
					    &gdc_m2m_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	mutex_destroy(&ctx->vq_mutex);
	dma_free_coherent(gdc->dev, GDC_PROG_BYTES, ctx->prog, ctx->prog_dma);
err_free:
	kfree(ctx);
	return ret;
}

static int gdc_release(struct file *file)
{
	struct gdc_ctx *ctx = gdc_file2ctx(file);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_destroy(&ctx->vq_mutex);
	dma_free_coherent(ctx->gdc->dev, GDC_PROG_BYTES, ctx->prog,
			  ctx->prog_dma);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations gdc_fops = {
	.owner		= THIS_MODULE,
	.open		= gdc_open,
	.release	= gdc_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static int gdc_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Samsung GDC", sizeof(cap->card));

	return 0;
}

static int gdc_enum_fmt_vid(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(formats))
		return -EINVAL;

	f->pixelformat = formats[f->index].fourcc;

	return 0;
}

static int gdc_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !gdc_find_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise = gdc_frmsize_stepwise;

	return 0;
}

static int gdc_g_fmt_vid(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gdc_ctx *ctx = gdc_file2ctx(file);

	f->fmt.pix_mp = gdc_get_q_data(ctx, f->type)->pix_fmt;

	return 0;
}

/*
 * The frame is warped in place, so the capture queue takes the output queue's
 * format, size and colorimetry as they are.
 */
static int gdc_try_fmt(struct file *file, struct v4l2_format *f)
{
	struct gdc_ctx *ctx = gdc_file2ctx(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct gdc_fmt *fmt;

	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		const struct gdc_q_data *src =
			gdc_get_q_data(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

		*pix = src->pix_fmt;
		return 0;
	}

	fmt = gdc_find_format(pix->pixelformat);
	if (!fmt)
		fmt = &formats[0];

	v4l2_apply_frmsize_constraints(&pix->width, &pix->height,
				       &gdc_frmsize_stepwise);
	v4l2_fill_pixfmt_mp_aligned(pix, fmt->fourcc, pix->width, pix->height,
				    GDC_STRIDE_ALIGN);
	pix->field = V4L2_FIELD_NONE;

	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	if (pix->xfer_func == V4L2_XFER_FUNC_DEFAULT)
		pix->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(pix->colorspace);
	if (pix->ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT)
		pix->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix->colorspace);
	if (pix->quantization == V4L2_QUANTIZATION_DEFAULT)
		pix->quantization =
			V4L2_MAP_QUANTIZATION_DEFAULT(false, pix->colorspace,
						      pix->ycbcr_enc);

	return 0;
}

static int gdc_s_fmt(struct file *file, struct v4l2_format *f)
{
	struct gdc_ctx *ctx = gdc_file2ctx(file);
	struct gdc_q_data *q_data = gdc_get_q_data(ctx, f->type);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	ret = gdc_try_fmt(file, f);
	if (ret)
		return ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	/* The output format is the capture format too */
	if (V4L2_TYPE_IS_OUTPUT(f->type) &&
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;

	q_data->pix_fmt = f->fmt.pix_mp;
	q_data->fmt = gdc_find_format(f->fmt.pix_mp.pixelformat);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		ctx->q_data[GDC_QUEUE_DST] = *q_data;

	return 0;
}

static int gdc_try_fmt_vid_cap(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	return gdc_try_fmt(file, f);
}

static int gdc_s_fmt_vid_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	return gdc_s_fmt(file, f);
}

static int gdc_try_fmt_vid_out(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	return gdc_try_fmt(file, f);
}

static int gdc_s_fmt_vid_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	return gdc_s_fmt(file, f);
}

static const struct v4l2_ioctl_ops gdc_ioctl_ops = {
	.vidioc_querycap		= gdc_querycap,

	.vidioc_enum_fmt_vid_cap	= gdc_enum_fmt_vid,
	.vidioc_enum_framesizes		= gdc_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane	= gdc_g_fmt_vid,
	.vidioc_try_fmt_vid_cap_mplane	= gdc_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap_mplane	= gdc_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out	= gdc_enum_fmt_vid,
	.vidioc_g_fmt_vid_out_mplane	= gdc_g_fmt_vid,
	.vidioc_try_fmt_vid_out_mplane	= gdc_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out_mplane	= gdc_s_fmt_vid_out,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ------------------------------------------------------------------------
 * Hardware
 */

/* The vendor's bring-up of the processor, in its order */
static const struct {
	u32 reg;
	u32 val;
} gdc_init_seq[] = {
	{ GDC_CMDQ_04A0, 0 },
	{ GDC_CMDQ_04A4, 1 },
	{ GDC_SET_CTRL, 1 },
	{ GDC_CMDQ_ENABLE, 1 },
	{ GDC_STAT_RDMACL_EN, 1 },
	{ GDC_CTRL_0664, 1 },
	{ GDC_FRO_GLOBAL_ENABLE, GDC_FRO_GLOBAL_ENABLE_ALL },
	{ GDC_GLOBAL_ENABLE_CLEAR, 1 },
	{ GDC_CTRL_0080, 0 },
	{ GDC_CTRL_0084, 0 },
	{ GDC_GLOBAL_ENABLE, 1 },
	{ GDC_INT0_ENABLE, GDC_INT0_ERRORS | GDC_INT0_CMDQ_HOLD |
			   GDC_INT0_FRAME_END },
	{ GDC_INT1_ENABLE, GDC_INT1_VOTF_LOST_FLUSH },
};

static int gdc_hw_init(struct gdc_device *gdc)
{
	unsigned int i;
	u32 val;
	int ret;

	gdc_write(gdc, GDC_SW_RESET, 1);
	ret = readl_poll_timeout(gdc->mmio + GDC_SW_RESET, val, !val, 10,
				 GDC_RESET_TIMEOUT_US);
	WRITE_ONCE(gdc->broken, ret);
	if (ret) {
		dev_err(gdc->dev, "reset did not complete\n");
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(gdc_init_seq); i++)
		gdc_write(gdc, gdc_init_seq[i].reg, gdc_init_seq[i].val);

	return 0;
}

static void gdc_hw_set_dma(struct gdc_device *gdc, u32 base,
			   const struct gdc_q_data *q_data,
			   struct vb2_buffer *vb)
{
	const struct v4l2_pix_format_mplane *pix = &q_data->pix_fmt;
	dma_addr_t luma = vb2_dma_contig_plane_dma_addr(vb, 0);
	dma_addr_t chroma;

	if (pix->num_planes > 1)
		chroma = vb2_dma_contig_plane_dma_addr(vb, 1);
	else
		chroma = luma + pix->plane_fmt[0].bytesperline * pix->height;

	gdc_write(gdc, base + GDC_DMA_COMP, 0);
	gdc_write(gdc, base + GDC_DMA_FORMAT, q_data->fmt->reg_format);
	gdc_write(gdc, base + GDC_DMA_LOSSY, 0);
	gdc_write(gdc, base + GDC_DMA_WIDTH, pix->width);
	gdc_write(gdc, base + GDC_DMA_HEIGHT, pix->height);
	gdc_write(gdc, base + GDC_DMA_STRIDE1, pix->plane_fmt[0].bytesperline);
	gdc_write(gdc, base + GDC_DMA_STRIDE2,
		  pix->plane_fmt[pix->num_planes > 1].bytesperline);
	gdc_write(gdc, base + GDC_DMA_VOTF, 0);
	gdc_write(gdc, base + GDC_DMA_BUSINFO, 0);
	gdc_write(gdc, base + GDC_DMA_PLANE1, lower_32_bits(luma));
	gdc_write(gdc, base + GDC_DMA_PLANE2, lower_32_bits(chroma));
	gdc_write(gdc, base + GDC_DMA_ENABLE, 1);
}

static void gdc_hw_set_core(struct gdc_device *gdc, const struct gdc_q_data *q)
{
	unsigned int w = q->pix_fmt.width, h = q->pix_fmt.height;
	u32 size = GDC_CORE_SIZE_VAL(w, h);
	u32 clamp = GDC_CORE_CLAMP(q->fmt->max_sample);
	u32 scale_x = (GDC_CORE_GRID_CELLS_X << GDC_CORE_GRID_SCALE_FRAC) / w;
	u32 scale_y = (GDC_CORE_GRID_CELLS_Y_REG << GDC_CORE_GRID_SCALE_FRAC) / h;

	gdc_write(gdc, GDC_CORE_CTRL, GDC_CORE_CTRL_VAL);
	gdc_write(gdc, GDC_CORE_MODE, GDC_CORE_MODE_LINEAR);
	gdc_write(gdc, GDC_CORE_1C08, 0);
	gdc_write(gdc, GDC_CORE_IN_SIZE, size);
	gdc_write(gdc, GDC_CORE_OUT_SIZE, size);
	gdc_write(gdc, GDC_CORE_IN_OFFSET, 0);
	gdc_write(gdc, GDC_CORE_SIZE, size);
	gdc_write(gdc, GDC_CORE_OFFSET, 0);
	gdc_write(gdc, GDC_CORE_GRID_SCALE, scale_y << 16 | scale_x);
	gdc_write(gdc, GDC_CORE_1C34, GDC_CORE_1C34_VAL);
	gdc_write(gdc, GDC_CORE_1C38, w << 16 | w);
	gdc_write(gdc, GDC_CORE_1C40, GDC_CORE_1C40_VAL);
	gdc_write(gdc, GDC_CORE_1C44, GDC_CORE_1C44_VAL);
	gdc_write(gdc, GDC_CORE_CLAMP_LUMA, clamp);
	gdc_write(gdc, GDC_CORE_CLAMP_CHROMA, clamp);
	gdc_write(gdc, GDC_CORE_1C60, GDC_CORE_1C6X_VAL);
	gdc_write(gdc, GDC_CORE_1C64, GDC_CORE_1C6X_VAL);
	gdc_write(gdc, GDC_CORE_1C68, GDC_CORE_1C6X_VAL);
}

static void gdc_device_run(void *priv)
{
	struct gdc_ctx *ctx = priv;
	struct gdc_device *gdc = ctx->gdc;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	v4l2_ctrl_request_setup(src_buf->vb2_buf.req_obj.req, &ctx->hdl);
	if (ctx->prog_dirty)
		gdc_build_program(ctx);
	v4l2_ctrl_request_complete(src_buf->vb2_buf.req_obj.req, &ctx->hdl);

	src_buf->sequence = ctx->q_data[GDC_QUEUE_SRC].sequence++;
	dst_buf->sequence = ctx->q_data[GDC_QUEUE_DST].sequence++;
	v4l2_m2m_buf_copy_metadata(src_buf, dst_buf);

	if (READ_ONCE(gdc->broken)) {
		v4l2_m2m_buf_done_and_job_finish(gdc->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		return;
	}

	gdc_write(gdc, GDC_INT0_CLEAR, ~0u);
	gdc_write(gdc, GDC_CMDQ_INT_CLEAR, ~0u);

	gdc_hw_set_dma(gdc, GDC_RDMA, &ctx->q_data[GDC_QUEUE_SRC],
		       &src_buf->vb2_buf);
	gdc_hw_set_dma(gdc, GDC_WDMA, &ctx->q_data[GDC_QUEUE_DST],
		       &dst_buf->vb2_buf);
	gdc_hw_set_core(gdc, &ctx->q_data[GDC_QUEUE_DST]);

	/* Start each grid port at its first word, as the vendor does */
	gdc_write(gdc, GDC_GRID_X_INDEX0, 0);
	gdc_write(gdc, GDC_GRID_X_INDEX1, 0);
	gdc_write(gdc, GDC_GRID_Y_INDEX0, 0);
	gdc_write(gdc, GDC_GRID_Y_INDEX1, 0);

	schedule_delayed_work(&gdc->watchdog,
			      msecs_to_jiffies(GDC_FRAME_TIMEOUT_MS));

	/*
	 * The queue streams the grid in and holds; the interrupt handler then
	 * releases the frame.
	 */
	gdc_write(gdc, GDC_CMDQ_QUE_CMD_L, lower_32_bits(ctx->prog_dma));
	gdc_write(gdc, GDC_CMDQ_QUE_CMD_M, GDC_CMDQ_MODE | GDC_PROG_HEADERS);
	gdc_write(gdc, GDC_CMDQ_QUE_CMD_H, GDC_CMDQ_QUE_CMD_H_VAL);
	gdc_write(gdc, GDC_CMDQ_QUE_CMD_START, 1);
}

static irqreturn_t gdc_irq_handler(int irq, void *dev_id)
{
	struct gdc_device *gdc = dev_id;
	u32 status = gdc_read(gdc, GDC_INT0_STATUS);

	if (!status)
		return IRQ_NONE;

	gdc_write(gdc, GDC_INT0_CLEAR, status);

	if (status & GDC_INT0_CMDQ_HOLD) {
		struct gdc_ctx *ctx = v4l2_m2m_get_curr_priv(gdc->m2m_dev);

		if (ctx) {
			gdc_write(gdc, GDC_GRID_X_PORT, ctx->last_vertex[0]);
			gdc_write(gdc, GDC_GRID_Y_PORT, ctx->last_vertex[1]);
		}
		gdc_write(gdc, GDC_CMDQ_ADD_TO_QUEUE_0, 1);
	}

	if (!(status & (GDC_INT0_FRAME_END | GDC_INT0_ERRORS)))
		return IRQ_HANDLED;

	gdc->irq_status = status;

	return IRQ_WAKE_THREAD;
}

static irqreturn_t gdc_irq_thread_fn(int irq, void *dev_id)
{
	struct gdc_device *gdc = dev_id;
	struct gdc_ctx *ctx = v4l2_m2m_get_curr_priv(gdc->m2m_dev);
	bool failed = gdc->irq_status & GDC_INT0_ERRORS;

	if (failed)
		dev_err(gdc->dev, "frame failed: interrupt status %#x\n",
			gdc->irq_status);

	if (!ctx) {
		dev_err(gdc->dev, "no context for the finished frame\n");
		return IRQ_HANDLED;
	}

	/* If the watchdog came first, it ends the frame */
	if (!cancel_delayed_work(&gdc->watchdog))
		return IRQ_HANDLED;

	v4l2_m2m_buf_done_and_job_finish(gdc->m2m_dev, ctx->fh.m2m_ctx,
					 failed ? VB2_BUF_STATE_ERROR :
						  VB2_BUF_STATE_DONE);

	return IRQ_HANDLED;
}

/* Without this, closing the device and sleep would wait for the frame forever */
static void gdc_watchdog(struct work_struct *work)
{
	struct gdc_device *gdc = container_of(to_delayed_work(work),
					      struct gdc_device, watchdog);
	struct gdc_ctx *ctx = v4l2_m2m_get_curr_priv(gdc->m2m_dev);

	if (!ctx)
		return;

	dev_err(gdc->dev, "frame did not finish\n");

	/* A late interrupt must not end the next frame */
	disable_irq(gdc->irq);
	gdc_hw_init(gdc);
	enable_irq(gdc->irq);

	v4l2_m2m_buf_done_and_job_finish(gdc->m2m_dev, ctx->fh.m2m_ctx,
					 VB2_BUF_STATE_ERROR);
}

static const struct v4l2_m2m_ops gdc_m2m_ops = {
	.device_run	= gdc_device_run,
};

static const struct media_device_ops gdc_m2m_media_ops = {
	.req_validate	= vb2_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

static void gdc_init_video_device(struct gdc_device *gdc)
{
	struct video_device *vfd = &gdc->vfd;

	vfd->vfl_dir = VFL_DIR_M2M;
	vfd->fops = &gdc_fops;
	vfd->device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	vfd->ioctl_ops = &gdc_ioctl_ops;
	vfd->minor = -1;
	vfd->release = video_device_release_empty;
	vfd->v4l2_dev = &gdc->v4l2_dev;
	vfd->lock = &gdc->vfd_mutex;

	strscpy(vfd->name, DRV_NAME, sizeof(vfd->name));
	mutex_init(vfd->lock);
	video_set_drvdata(vfd, gdc);
}

static int gdc_power_on(struct gdc_device *gdc)
{
	int ret;

	ret = pm_runtime_resume_and_get(gdc->dev);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gdc->clk);
	if (ret)
		goto err_put;

	mutex_lock(&gdc->power_lock);
	/* This resets the block, which others may use already */
	if (!atomic_read(&gdc->users))
		ret = gdc_hw_init(gdc);
	else if (READ_ONCE(gdc->broken))
		ret = -EIO;
	if (!ret)
		atomic_inc(&gdc->users);
	mutex_unlock(&gdc->power_lock);
	if (ret)
		goto err_clk;

	return 0;

err_clk:
	clk_disable_unprepare(gdc->clk);
err_put:
	pm_runtime_put(gdc->dev);
	return ret;
}

static void gdc_power_off(struct gdc_device *gdc)
{
	mutex_lock(&gdc->power_lock);
	atomic_dec(&gdc->users);
	mutex_unlock(&gdc->power_lock);
	clk_disable_unprepare(gdc->clk);
	pm_runtime_put(gdc->dev);
}

/* Let the running frame finish before sleep, and keep the others for later */
void becore_gdc_suspend(struct gdc_device *gdc)
{
	v4l2_m2m_suspend(gdc->m2m_dev);
}

/* Applications are still frozen, so none can start or stop a stream here */
void becore_gdc_resume(struct gdc_device *gdc)
{
	/* If this fails, the frames end with an error */
	if (atomic_read(&gdc->users))
		gdc_hw_init(gdc);

	v4l2_m2m_resume(gdc->m2m_dev);
}

/*
 * The back end is built in and never removed, so neither is this: what probe
 * sets up stays registered for as long as the system runs.
 */
int becore_gdc_init(struct platform_device *pdev, struct gdc_device **out)
{
	struct device *dev = &pdev->dev;
	struct gdc_device *gdc;
	struct resource *res;
	int ret;

	/* A back end described without its GDC is one, without it */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "gdc");
	if (!res)
		return 0;

	gdc = devm_kzalloc_obj(dev, *gdc);
	if (!gdc)
		return -ENOMEM;
	gdc->dev = dev;

	gdc->clk = devm_clk_get(dev, "gdc");
	if (IS_ERR(gdc->clk))
		return dev_err_probe(dev, PTR_ERR(gdc->clk),
				     "cannot get the GDC clock\n");

	gdc->mmio = devm_ioremap_resource(dev, res);
	if (IS_ERR(gdc->mmio))
		return dev_err_probe(dev, PTR_ERR(gdc->mmio), "cannot map gdc\n");
	/* The command queue names the grid ports by their bus address */
	gdc->mmio_phys = res->start;

	gdc->irq = platform_get_irq_byname(pdev, "gdc-int0");
	if (gdc->irq < 0)
		return gdc->irq;

	mutex_init(&gdc->power_lock);
	INIT_DELAYED_WORK(&gdc->watchdog, gdc_watchdog);

	ret = devm_request_threaded_irq(dev, gdc->irq, gdc_irq_handler,
					gdc_irq_thread_fn, 0, "gdc-int0", gdc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request gdc-int0\n");

	ret = v4l2_device_register(dev, &gdc->v4l2_dev);
	if (ret)
		return ret;

	gdc_init_video_device(gdc);

	gdc->m2m_dev = v4l2_m2m_init(&gdc_m2m_ops);
	if (IS_ERR(gdc->m2m_dev)) {
		ret = PTR_ERR(gdc->m2m_dev);
		dev_err(dev, "failed to init mem2mem device\n");
		goto err_v4l2;
	}

	gdc->mdev.dev = dev;
	strscpy(gdc->mdev.model, DRV_NAME, sizeof(gdc->mdev.model));
	media_device_init(&gdc->mdev);
	gdc->mdev.ops = &gdc_m2m_media_ops;
	gdc->v4l2_dev.mdev = &gdc->mdev;

	ret = video_register_device(&gdc->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "failed to register video device\n");
		goto err_m2m;
	}

	ret = v4l2_m2m_register_media_controller(gdc->m2m_dev, &gdc->vfd,
						 MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER);
	if (ret) {
		dev_err(dev, "failed to init mem2mem media controller\n");
		goto err_video;
	}

	ret = media_device_register(&gdc->mdev);
	if (ret) {
		dev_err(dev, "failed to register media device\n");
		goto err_m2m_mc;
	}

	*out = gdc;

	return 0;

err_m2m_mc:
	v4l2_m2m_unregister_media_controller(gdc->m2m_dev);
err_video:
	video_unregister_device(&gdc->vfd);
err_m2m:
	media_device_cleanup(&gdc->mdev);
	v4l2_m2m_release(gdc->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&gdc->v4l2_dev);
	return ret;
}
