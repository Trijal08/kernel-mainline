/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (c) Samsung Electronics Co., Ltd.
 *
 * SoC-independent types shared between the Exynos9-class DECON core
 * (exynos9_decon.c) and the per-SoC low-level register back-ends
 * (exynos910 in exynos9_decon.c, gs301 in exynos9_decon_gs301.c).
 *
 * The register maps of the exynos910 (Exynos Auto v9) and Google Tensor
 * "gs301" DECON revisions collide by macro name and cannot share a
 * translation unit, so each back-end lives in its own .c with its own
 * register header and exports a decon_cal_ops vtable consumed here.
 */

#ifndef _EXYNOS9_DECON_H_
#define _EXYNOS9_DECON_H_

#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <video/videomode.h>

#include "exynos_dpp.h"
#include "exynos_drm_drv.h"

struct device;
struct dentry;
struct drm_crtc_state;
struct drm_device;
struct clk;
struct platform_device;
struct exynos_dpp_context;

enum decon_type {
	EXYNOS9_DECON0 = 0,
	EXYNOS9_DECON1 = 1,
	EXYNOS9_DECON2 = 2,
};

enum decon_op_mode {
	DECON_VIDEO_MODE = 0,
	DECON_MIPI_COMMAND_MODE = 1,
	/* TODO: ADD DP command mode */
};

enum decon_te_mode { DECON_HW_TRIG = 0, DECON_SW_TRIG };

enum decon_set_trig { DECON_TRIG_MASK = 0, DECON_TRIG_UNMASK };

enum decon_out_type {
	DECON_OUT_DSI0 = 1 << 0,
	DECON_OUT_DSI1 = 1 << 1,
	DECON_OUT_DSI = DECON_OUT_DSI0 | DECON_OUT_DSI1,
	DECON_OUT_DP0_SST1 = 1 << 4,
	DECON_OUT_DP0_SST2 = 1 << 5,
	DECON_OUT_DP0_SST3 = 1 << 6,
	DECON_OUT_DP0_SST4 = 1 << 7,
	DECON_OUT_DP1_SST1 = 1 << 8,
	DECON_OUT_DP1_SST2 = 1 << 9,
	DECON_OUT_DP1_SST3 = 1 << 10,
	DECON_OUT_DP1_SST4 = 1 << 11,
	DECON_OUT_DP0 = DECON_OUT_DP0_SST1 | DECON_OUT_DP0_SST2 |
			DECON_OUT_DP0_SST3 | DECON_OUT_DP0_SST4,
	DECON_OUT_DP1 = DECON_OUT_DP1_SST1 | DECON_OUT_DP1_SST2 |
			DECON_OUT_DP1_SST3 | DECON_OUT_DP1_SST4,
	DECON_OUT_DP = DECON_OUT_DP0 | DECON_OUT_DP1,

	DECON_OUT_WB = 1 << 12,
};

enum decon_dsi_mode {
	DSI_MODE_SINGLE = 0,
	DSI_MODE_DUAL_DSI,
	DSI_MODE_DUAL_DISPLAY,
	DSI_MODE_NONE
};

enum decon_irq {
	DECON_IRQ_FS = 0,
	DECON_IRQ_FD,
	DECON_IRQ_EXT,
	DECON_IRQ_DQE_DIM_S,
	DECON_IRQ_DQE_DIM_E,
};

enum decon_blend_mode {
	DECON_BLENDING_NONE = 0x0,
	DECON_BLENDING_PREMULT = 0x1,
	DECON_BLENDING_COVERAGE = 0x2,
	DECON_BLENDING_MAX = 0x3,
};

struct decon_mode {
	enum decon_op_mode op_mode;
	enum decon_dsi_mode dsi_mode;
	enum decon_te_mode te_mode;
};

struct decon_config {
	enum decon_out_type out_type;
	unsigned int image_height;
	unsigned int image_width;
	unsigned int out_bpc;
	/* depth from the DPPs to the blender, 10 if any plane needs it */
	unsigned int in_bpc;
	struct exynos_dpp_signal signal;
	/* userspace asked for a variable refresh rate, and has got it */
	bool vrr_enabled;
	bool vrr;
	struct decon_mode mode;
	unsigned int fps;
	const struct drm_dsc_config *dsc;
};

struct win_color_map {
	bool en;
	u32 val;
};

struct decon_win_config {
	u32 x, y, w, h;
	u32 start_time;
	u32 alpha;
	enum decon_blend_mode blend_mode;
	struct win_color_map color_map;
	u32 dpp_type;
};

/* One window of the DECON's slice of the bank, and the channel feeding it. */
struct decon_win {
	u32 idx;
	/* the window of the bank it is shown in, by its place in the stack */
	int hw_idx;
	struct decon_win_config config;
	struct exynos_dpp_context *dpp;
	struct exynos_drm_plane plane;
	struct exynos_drm_plane_config plane_config;
};

/*
 * Windows this DECON registers as DRM planes, and which of them is the
 * primary and the cursor. The hardware has a bank of windows shared between
 * the DECONs and a pool of DPP/IDMA channels to feed them; a DECON takes a
 * contiguous slice of the bank starting at @first_win and one channel per
 * window from its "dpps" list.
 */
#define WINDOWS_NR	14
#define PRIMARY_WIN	0
#define CURSOR_WIN	(WINDOWS_NR - 1)

/*
 * what is read and written, and the most of it at either port, in kB/s, and the
 * clock to go with it in kHz
 */
struct decon_bw {
	u32 total;
	u32 peak;
	u32 clk;
	bool urgent;
};

struct icc_path;

struct decon_context {
	u32 idx;
	u32 plane_mask;
	enum decon_type type;
	struct device *dev;
	struct drm_device *drm_dev;
	struct exynos_drm_crtc *crtc;
	struct decon_win win[WINDOWS_NR];
	u32 win_cnt;
	u32 first_win;
	u32 disable_mask;
	/* which plane is in each window, and windows that may have to be shut */
	struct decon_win *win_owner[WINDOWS_NR];
	u32 win_touched;
	u32 win_stale;
	struct videomode v_mode;
	struct decon_config config;
	struct drm_dsc_config dp_dsc;

	struct clk *aclk;

	u32 irq_fd; /* frame done */
	/* tracks irq_fd's masking, which disable_irq() nests */
	bool enabled;
	/* video mode: DECON_EN has been set once since enable */
	int te_irq; /* panel hardware TE, drives vblank in command mode */
	unsigned int te_count;
	/* completes the vblank when a command-mode frame never starts */
	struct timer_list vblank_timer;
	/* fires when an armed frame is never reported done */
	struct timer_list frame_timer;
	struct work_struct recovery_work;
	/* resets since the last good frame, and since boot */
	atomic_t recovery_attempts;
	unsigned int recovery_count;
	/* the next frame is wanted in memory, and the last one was */
	bool wb_requested;
	bool wb_on;
	/* the frame is still to be written, so is not over when it is sent */
	atomic_t wb_pending;
	/* entries in the gamma and degamma tables, 0 without colour management */
	unsigned int lut_size;
	/* some colour stage is in use */
	bool color_on;
	/* the in_bpc the colour stages were set up for, 0 after a reset */
	unsigned int color_bpc;
	enum exynos_dpp_signal_type color_signal;
	/* the histogram is counting, which needs the DQE running too */
	bool histogram_on;
	int irq_ext; /* resource conflict and timeout, 0 if not wired up */
	/* frames armed but not yet frame-done; the trigger masks at zero */
	atomic_t frames_pending;
	wait_queue_head_t frame_done_wq;

	/* device ops */
	const struct decon_cal_ops *cal_ops;

	struct icc_path *icc_path;
	/* what the channels run at, if it can be changed, and its limit in kHz */
	struct clk *dvfs;
	unsigned long clk_set;
	u32 max_clk;
	/* guards the two below */
	struct mutex bw_lock;
	struct decon_bw bw_set, bw_wanted;
	struct delayed_work bw_work;

	/* when the panel asked for the frame that is being sent */
	ktime_t frame_start;
	/* took too long to get there, since boot */
	u32 late_frames;

	struct {
		void __iomem *main, *win, *sub, *wincon;
		/* not all of them have these */
		void __iomem *dqe, *dqe_cgc;
		phys_addr_t dqe_phys;
		/* its stages are used, and dither in place of the plain one */
		bool dqe_on_path;
	} gs301;
};

/*
 * SoC-specific low-level DECON operations.
 *
 * The Exynos9-class DECON IP is shared in shape across revisions - the
 * DRM/CRTC plumbing, the plane/window model and the decon_win_config layout
 * are identical - but the register map itself was re-laid-out between
 * exynos910 (Exynos Auto v9) and the Google Tensor "gs301" family (vendor
 * cal_9865): the SFR block bases differ, most register offsets differ, and a
 * few registers (SRAM allocation, data path) have a different programming
 * model entirely, not merely a different offset.
 *
 * Everything that actually touches the hardware is therefore reached through
 * this vtable, selected from the match data in decon_probe(). The generic core
 * in exynos9_decon.c (mode_valid, atomic_begin/flush, update/disable_plane,
 * irq dispatch, enable/disable) is SoC-independent and calls only through
 * ctx->cal_ops.
 */
struct decon_cal_ops {
	/* map the SFR blocks for this SoC's register topology */
	int (*init)(struct decon_context *ctx, struct platform_device *pdev);
	int (*enable)(struct decon_context *ctx);
	int (*disable)(struct decon_context *ctx);
	void (*set_te)(struct decon_context *ctx, enum decon_set_trig trig);
	void (*enable_window)(struct decon_context *ctx, u32 win_idx,
			      struct decon_win_config *config);
	void (*disable_window)(struct decon_context *ctx, u32 win_idx);
	void (*win_update_req)(struct decon_context *ctx, u32 win_idx);
	/* debug: INT_PEND in the low half, INT_PEND_EXTRA in the high half */
	u32 (*int_pend)(struct decon_context *ctx);
	u32 (*win_status)(struct decon_context *ctx, u32 win_idx);
	u32 (*win_update_req_get)(struct decon_context *ctx, u32 win_idx);
	void (*update_req_global)(struct decon_context *ctx);
	/* optional: apply config.in_bpc with the next update */
	void (*set_in_bpc)(struct decon_context *ctx);
	/* optional: feed the writeback path with the next update, or stop */
	void (*set_writeback)(struct decon_context *ctx, bool on);
	/* for a DECON with lut_size: apply the CRTC state's colour properties */
	void (*debugfs_init)(struct decon_context *ctx, struct dentry *root);
	void (*set_color)(struct decon_context *ctx,
			  const struct drm_crtc_state *state);
	u32 (*clear_interrupt)(struct decon_context *ctx, enum decon_irq irq);
};

extern const struct decon_cal_ops gs301_decon_cal_ops;


static inline struct decon_win *plane_to_decon_win(struct drm_plane *plane)
{
	return container_of(to_exynos_plane(plane), struct decon_win, plane);
}

u32 decon_dp_dsc_clk(const struct drm_display_mode *mode, unsigned int encoders);
int decon_bw_init(struct decon_context *ctx);
bool decon_clk_check(struct decon_context *ctx,
		     const struct drm_plane_state *state,
		     const struct drm_display_mode *mode);
void decon_bw_begin(struct decon_context *ctx);
void decon_bw_stop(struct decon_context *ctx);

#endif /* _EXYNOS9_DECON_H_ */
