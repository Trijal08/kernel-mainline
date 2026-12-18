/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef S5P_MFC_QOS_H_
#define S5P_MFC_QOS_H_

#include <linux/types.h>

#define S5P_MFC_QOS_SAMPLES 32

/* Queue-side fields are serialized by mfc_mutex; feature flags by irqlock. */
struct s5p_mfc_qos {
	u64 timestamps[S5P_MFC_QOS_SAMPLES];
	u32 bytes[S5P_MFC_QOS_SAMPLES];
	unsigned int count;
	unsigned int next;
	bool active;
	bool tiled;
	bool mbaff;
};

/**
 * struct s5p_mfc_qos_step - a clock rate for a workload
 * @threshold:	weighted 16x16 macroblocks a second above which it is needed
 * @rate:	clock rate in Hz
 * @firmware_us: firmware time per frame at this rate
 * @tag:	interconnect tag for this rate's bus settings
 */
struct s5p_mfc_qos_step {
	u32 threshold;
	u32 rate;
	u32 firmware_us;
	u32 tag;
};

/**
 * struct s5p_mfc_qos_rate - a clock rate and the bitrate it keeps up with
 * @rate:	clock rate in Hz
 * @kbps:	highest bitrate at this rate, in kbit/s
 * @tag:	interconnect tag for this rate's bus settings
 */
struct s5p_mfc_qos_rate {
	u32 rate;
	u32 kbps;
	u32 tag;
};

/**
 * struct s5p_mfc_qos_bw - memory traffic per UHD frame a second, in kB/s
 * @peak:	peak bandwidth
 * @read:	average read bandwidth
 * @write:	average write bandwidth
 */
struct s5p_mfc_qos_bw {
	u32 peak;
	u32 read;
	u32 write;
};

/* Memory traffic indices: by codec, then the 10-bit decoders */
enum {
	S5P_MFC_QOS_H264,
	S5P_MFC_QOS_HEVC,
	S5P_MFC_QOS_VP8,
	S5P_MFC_QOS_VP9,
	S5P_MFC_QOS_OTHER,
	S5P_MFC_QOS_HEVC_10BIT,
	S5P_MFC_QOS_VP9_10BIT,
	S5P_MFC_QOS_BW_COUNT,
};

/**
 * struct s5p_mfc_qos_data - an SoC's clock rates and memory traffic
 * @dec_steps:	decoding rates by increasing workload, the first the lowest
 * @num_dec_steps: number of @dec_steps
 * @enc_steps:	encoding rates by increasing workload
 * @num_enc_steps: number of @enc_steps
 * @rates:	rates by the bitrate they keep up with, the first the lowest
 * @num_rates:	number of @rates
 * @dec_bw:	decoding memory traffic, by S5P_MFC_QOS_* index
 * @enc_bw:	encoding memory traffic, by codec index
 * @uhd60_rate:	the least rate for decoding UHD at 60 frames a second
 */
struct s5p_mfc_qos_data {
	const struct s5p_mfc_qos_step *dec_steps;
	unsigned int num_dec_steps;
	const struct s5p_mfc_qos_step *enc_steps;
	unsigned int num_enc_steps;
	const struct s5p_mfc_qos_rate *rates;
	unsigned int num_rates;
	struct s5p_mfc_qos_bw dec_bw[S5P_MFC_QOS_BW_COUNT];
	struct s5p_mfc_qos_bw enc_bw[S5P_MFC_QOS_OTHER + 1];
	u32 uhd60_rate;
};

extern const struct s5p_mfc_qos_data s5p_mfc_qos_zumapro;

struct s5p_mfc_ctx;
struct s5p_mfc_dev;
struct vb2_buffer;
struct vb2_queue;

int s5p_mfc_qos_queue(struct vb2_buffer *vb);
void s5p_mfc_qos_stop(struct vb2_queue *q);
void s5p_mfc_qos_release(struct s5p_mfc_ctx *ctx);
int s5p_mfc_qos_restore(struct s5p_mfc_dev *dev);
void s5p_mfc_qos_cleanup(struct s5p_mfc_dev *dev);

#endif
