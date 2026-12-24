/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _BIGWAVE_AV1_GRAIN_H_
#define _BIGWAVE_AV1_GRAIN_H_

#include <linux/types.h>
#include <linux/v4l2-controls.h>

/* As the hardware reads it */
struct bigwave_av1_film_grain {
	u8 scaling_lut_y[256];
	u8 scaling_lut_cb[256];
	u8 scaling_lut_cr[256];
	s16 cropped_luma_grain_block[4096];
	s16 cropped_cb_grain_block[1024];
	s16 cropped_cr_grain_block[1024];
};

int bigwave_av1_fill_film_grain(struct bigwave_av1_film_grain *fgmem,
				const struct v4l2_ctrl_av1_film_grain
					*film_grain,
				int bit_depth);

#endif /* _BIGWAVE_AV1_GRAIN_H_ */
