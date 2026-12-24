/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The AOC's audio control interface: the commands the coprocessor's firmware
 * accepts and the structures they are framed in.  This is firmware ABI, not
 * this driver's own interface, and is kept apart from the driver for that
 * reason.  The names follow the vendor's aoc-interface headers so the two can
 * be compared.
 *
 * Copyright 2025 Trijal Saha - <trijalsaha2012@gmail.com>
 */

#ifndef __AOC_AUDIO_IPC_H__
#define __AOC_AUDIO_IPC_H__

#include <linux/types.h>

/*
 * AOC control-command framing (from the vendor aoc-interface): a CONTAINER_HDR
 * (type/counter/length) followed by a command id and reply field.
 */
#define AOC_CMD_TYPE_CMD		0
#define AOC_CMD_AUDIO_OUTPUT_SOURCE_ID	201
/*
 * Binding the telephony endpoint only routes it; nothing runs it.  Starting the
 * modem's audio flow is a separate bare-header command, which the vendor stack
 * issues from its telephony PCM's prepare ("Binding modem to start audio
 * flow").  Without it a call connects, the wire is clocked, the amplifiers are
 * powered, and both directions are silent.
 */
#define AOC_CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_START_ID	256
#define AOC_CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_STOP_ID	257
/* MODEM also works for VoLTE */
/* The DSP only takes the downlink of a call in the telephony mode */
#define AOC_CMD_AUDIO_OUTPUT_DSP_MODE_SET_ID	277
#define AOC_DSP_MODE_AMBIENT		0

/*
 * The microphones go to the modem directly, together with the reference for the
 * echo cancellation. This has to start before the sink is bound.
 */
#define AOC_CMD_AUDIO_INPUT_MODEM_INPUT_START2_ID	324
#define AOC_CMD_AUDIO_INPUT_MODEM_INPUT_STOP_ID		211
/* enum ModemInputIndex */
#define AOC_MODEM_MIC_INPUT_INDEX			0
/* Microphone input of a call */

struct aoc_cmd_hdr {
	u8 type;
	u8 cntr;
	__le16 len;
	__le16 id;
	__le16 reply;
} __packed;

/* Enable/disable a playback source (entry point) in the AOC. */
struct cmd_audio_output_source {
	struct aoc_cmd_hdr hdr;
	u8 source;
	u8 on;
} __packed;

/*
 * The firmware needs the format and the size of the ring before the source is
 * turned on
 */
#define AOC_CMD_AUDIO_OUTPUT_EP_SETUP_ID	206
#define AOC_CMD_AUDIO_OUTPUT_EP_SETUP2_ID	298
#define AOC_EP_MODE_PLAYBACK			0
#define AOC_WATERMARK_DEFAULT			48000
#define AOC_WIDTH_16_BIT			1	/* enum BitsPerSample */
#define AOC_WIDTH_32_BIT			3
#define AOC_FRMT_FIXED_POINT			1	/* enum Format */
#define AOC_SR_44K1HZ				4	/* enum SampleRate */
#define AOC_SR_48KHZ				5

struct aoc_chan_metadata {
	u8 chan;
	u8 bits;
	u8 sr;
	u8 format;
	u8 offset;
} __packed;

struct aoc_ep_descriptor {
	__le32 address;
	__le32 watermark;
	__le32 length;
	struct aoc_chan_metadata metadata;
	u8 channel;
	u8 wraparound;
} __packed;

struct cmd_audio_output_ep_setup {
	struct aoc_cmd_hdr hdr;
	struct aoc_ep_descriptor d;
	u8 mode;
} __packed;

struct cmd_audio_output_ep_setup2 {
	struct aoc_cmd_hdr hdr;
	u8 channel;
	__le32 buffer_size;
	__le32 period_size;
	u8 mode;
} __packed;

/* Route a source to a sink; without this the source has nowhere to play. */
#define AOC_CMD_AUDIO_OUTPUT_BIND_ID		271	/* the "bind2" form */
/* enum AUDIO_SINKS_ID */
#define AOC_SINK_SPEAKER			0

struct cmd_audio_output_bind {
	struct aoc_cmd_hdr hdr;
	u8 src;
	u8 dst;
	u8 bind;
} __packed;

/*
 * Volume of a source on a sink, up to AOC_SPEAKER_VOLUME_MAX. The default of
 * the firmware is low.
 */
#define AOC_CMD_AUDIO_OUTPUT_SET_PARAM_ID	209
#define AOC_AUDIO_SINK_BLOCK_ID_BASE		16
/* Parameters of the telephony sink, before and after a call starts */
#define AOC_TELEPHONY_SINK_BLOCK			19
#define AOC_TELEPHONY_BLOCK_KEY			16
/* The "before" value in the capture above is 0; only POST is ever sent. */
#define AOC_TELEPHONY_COMPONENT_POST		30
#define AOC_SPEAKER_VOLUME_MAX			1000	/* stock chip->volume */

struct cmd_audio_output_set_param {
	struct aoc_cmd_hdr hdr;
	u8 block;
	u8 component;
	__le32 key;
	__le32 val;
} __packed;

/* Recording has a ring and a control channel of its own */
#define AOC_CAPTURE_SERVICE	"audio_capture0"
#define AOC_INPUT_CTRL_SERVICE	"audio_input_control"
/* the entry point audio_capture0 feeds */
#define AOC_CAPTURE_SOURCE	0

#define AOC_CMD_AUDIO_INPUT_START_ID		208
#define AOC_CMD_AUDIO_INPUT_STOP_ID		209
#define AOC_CMD_AUDIO_INPUT_START_DATA_ID	293
#define AOC_CMD_AUDIO_INPUT_MIC_PARAMS_ID	224
#define AOC_CMD_AUDIO_INPUT_MIC_PARAMS2_ID	359
/* APInputProcessorInputIndex */
#define AOC_MIC_SRC_AP				1
#define AOC_MIC_PROCESS_RAW			0	/* APMicProcessIndex */
#define AOC_MIC_PDM_MAX				4

/* Both gains are zero by default. These are the values of the vendor driver. */
#define AOC_CMD_AUDIO_INPUT_SET_MIC_HP_GAIN_ID	254	/* high-power HW gain */
/* generic input parameter */
#define AOC_CMD_AUDIO_INPUT_SET_PARAM_ID	233
/* mic preamp, centibels (20 dB) */
#define AOC_MIC_HW_GAIN_CB			200
/* record soft gain, dB */
#define AOC_MIC_REC_SOFT_GAIN_DB		22
#define AOC_PARAM_BLOCK_MIC			136
#define AOC_PARAM_COMP_REC_GAIN			30
#define AOC_PARAM_KEY_DB			16

/* Turn the AP mic source on or off (the "on" is the START command). */
struct cmd_audio_input_start {
	struct aoc_cmd_hdr hdr;
	u8 mic_input_source;
} __packed;

/* The mics' format and lane mapping. */
struct cmd_audio_input_mic_params {
	struct aoc_cmd_hdr hdr;
	struct aoc_chan_metadata format;
	u8 pdm_mask;
	u8 period_ms;
	u8 num_periods;
	u8 interleaving[AOC_MIC_PDM_MAX];
	u8 sample_rate;
	u8 mic_process_index;
} __packed;

/* The capture ring geometry (bytes), like the playback endpoint's setup2. */
struct cmd_audio_input_mic_params2 {
	struct aoc_cmd_hdr hdr;
	u8 channel;
	__le32 buffer_size;
	__le32 period_size;
} __packed;

/* The mic preamp gain, in centibels. */
struct cmd_audio_input_hw_gain {
	struct aoc_cmd_hdr hdr;
	__le32 gain_cb;
} __packed;

/* A generic input-processor parameter (here, the record soft gain). */
struct cmd_audio_input_set_param {
	struct aoc_cmd_hdr hdr;
	u8 block;
	u8 component;
	__le32 key;
	__le32 val;
} __packed;

#endif /* __AOC_AUDIO_IPC_H__ */
