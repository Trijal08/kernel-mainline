// SPDX-License-Identifier: GPL-2.0
/*
 * Google AOC sound card
 *
 * Copyright 2026 Trijal Saha <trijalsaha2012@gmail.com>
 *
 * The front end is a ring in shared memory, and the back end the TDM port of
 * the AOC, which mixes and resamples in between. A call stays in the
 * coprocessor, so it is a codec-to-codec link.
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/workqueue.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include <linux/soc/google/aoc.h>

#include <sound/cs35l41.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "aoc-audio.h"
#include "aoc-audio-ipc.h"

/* The ring the AOC drains is 16K; keep the staging buffer a few of those. */
/* Six times the ring, which only has 42 ms, to allow for scheduling delays */
#define AOC_PCM_BUFFER_BYTES	(16384 * 6)
#define AOC_PCM_TICK_NS		(10 * NSEC_PER_MSEC)
/* Entry point 1 is for low latency and needs its data in advance */
#define AOC_PLAYBACK_SERVICE	"audio_playback1"
#define AOC_PLAYBACK_SOURCE	1
/* The downlink of a call is a source without an entry point or a ring */
#define AOC_SRC_TELEPHONY_DOWNLINK	8
#define AOC_OUTPUT_CTRL_SERVICE	"audio_output_control"

/*
 * The port has four slots of 32 bits at 48 kHz, and an amplifier uses one of
 * them
 */
#define AOC_TDM0_SLOTS		4
#define AOC_TDM0_SLOT_WIDTH	32
#define AOC_TDM0_RATE		48000
#define AOC_TDM0_CHANNELS	2
/* 24 bits of audio in each 32-bit slot: the amplifiers are 24-bit parts. */
#define AOC_TDM0_FORMAT		SNDRV_PCM_FORMAT_S24_LE
#define AOC_TDM0_FMTBIT		SNDRV_PCM_FMTBIT_S24_LE

/* Per-open stream state. */
struct aoc_audio_stream {
	struct aoc_service *svc;
	struct snd_pcm_substream *substream;
	/* the AOC does not interrupt us */
	struct hrtimer tick;
	/* half a period; see hw_params */
	u64 tick_ns;
	/* the tick cannot enter the core */
	struct work_struct period_work;
	bool playback;
	u32 ring;				/* AOC ring size in bytes */
	struct device *dev;			/* for the debug lines below */
	/* AOC entry point = PCM device */
	u8 source;
	u32 base;				/* AOC byte position at start */
	snd_pcm_uframes_t pushed;		/* frames handed to the ring */
	/* serialises ring fill: .ack vs tick */
	spinlock_t ring_lock;
	/*
	 * hrtimer_try_to_cancel() can't wait, so this ends a timer that still
	 * runs
	 */
	bool running;
};

/*
 * The driver data of the device is the card, which is part of struct aoc_audio
 */
static struct aoc_audio *substream_to_aud(struct snd_pcm_substream *substream)
{
	return container_of(snd_soc_substream_to_rtd(substream)->card,
			    struct aoc_audio, card);
}

/* Only the front end has a ring */
static bool aoc_pcm_is_be(struct snd_pcm_substream *substream)
{
	return snd_soc_substream_to_rtd(substream)->dai_link->no_pcm;
}

/* The gains can be changed while recording */
/* generous headroom over stock's 130 */
#define AOC_MIC_HW_GAIN_CB_MAX		400
#define AOC_MIC_SOFT_GAIN_DB_MAX	40

/* The record gain is in dB and mutes at zero, the preamp gain is in 0.1 dB */
static const DECLARE_TLV_DB_SCALE(aoc_mic_capture_tlv, 0, 100, 1);
static const DECLARE_TLV_DB_SCALE(aoc_mic_boost_tlv, 0, 10, 0);

static int aoc_mic_gain_info(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_info *ui)
{
	ui->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	ui->count = 1;
	ui->value.integer.min = 0;
	ui->value.integer.max = (kc->private_value == AOC_PARAM_KEY_DB) ?
					AOC_MIC_SOFT_GAIN_DB_MAX :
					AOC_MIC_HW_GAIN_CB_MAX;
	return 0;
}

static int aoc_mic_gain_get(struct snd_kcontrol *kc,
			    struct snd_ctl_elem_value *uc)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	struct aoc_audio *aud;

	aud = container_of(card, struct aoc_audio, card);

	uc->value.integer.value[0] = (kc->private_value == AOC_PARAM_KEY_DB) ?
					     aud->mic_soft_gain_db :
					     aud->mic_hw_gain_cb;
	return 0;
}

static int aoc_mic_gain_put(struct snd_kcontrol *kc,
			    struct snd_ctl_elem_value *uc)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	long val = uc->value.integer.value[0];
	struct aoc_audio *aud;
	int *slot, max;

	aud = container_of(card, struct aoc_audio, card);
	if (kc->private_value == AOC_PARAM_KEY_DB) {
		slot = &aud->mic_soft_gain_db;
		max = AOC_MIC_SOFT_GAIN_DB_MAX;
	} else {
		slot = &aud->mic_hw_gain_cb;
		max = AOC_MIC_HW_GAIN_CB_MAX;
	}
	val = clamp(val, 0L, (long)max);
	if (val == *slot)
		return 0;

	*slot = val;
	aoc_audio_mic_gain(aud);	/* a no-op until the AOC is up */
	return 1;
}

/* The firmware has no mute, so set the gains to zero */
static int aoc_mic_switch_get(struct snd_kcontrol *kc,
			      struct snd_ctl_elem_value *uc)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	struct aoc_audio *aud;

	aud = container_of(card, struct aoc_audio, card);

	uc->value.integer.value[0] = !aud->mic_muted;
	return 0;
}

static int aoc_mic_switch_put(struct snd_kcontrol *kc,
			      struct snd_ctl_elem_value *uc)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	bool muted = !uc->value.integer.value[0];
	struct aoc_audio *aud;

	aud = container_of(card, struct aoc_audio, card);
	if (muted == aud->mic_muted)
		return 0;

	aud->mic_muted = muted;
	aoc_audio_mic_gain(aud);	/* a no-op until the AOC is up */

	/* A call has no gain for its uplink, so stop it instead */
	if (aud->voice_mic_on)
		aoc_voice_mic_set(aud, !muted);
	return 1;
}

/*
 * A call can only be attenuated in the amplifiers. The speaker uses both of
 * them and the earpiece the left one, with a limit that is below that of the
 * hardware.
 */
/* -14 dB, the near-field backoff */
#define AOC_AMP_VOL_EARPIECE_MAX	705
#define AOC_AMP_VOL_SPEAKER_MAX		817	/* 0 dB, unity */

static const char * const aoc_amp_vol_ctl[] = {
	"Digital PCM Volume",		/* the left amplifier */
	"R Digital PCM Volume",		/* and the right */
};

/*
 * Both mirror the amplifiers' own scale, which is 0 to mute and 0.125 dB a
 * step.
 */
static const DECLARE_TLV_DB_RANGE(aoc_earpiece_tlv,
		0, 0, TLV_DB_SCALE_ITEM(TLV_DB_GAIN_MUTE, 0, 1),
		1, AOC_AMP_VOL_EARPIECE_MAX, TLV_DB_MINMAX_ITEM(-10200, -1400));
static const DECLARE_TLV_DB_RANGE(aoc_speaker_tlv,
		0, 0, TLV_DB_SCALE_ITEM(TLV_DB_GAIN_MUTE, 0, 1),
		1, AOC_AMP_VOL_SPEAKER_MAX, TLV_DB_MINMAX_ITEM(-10200, 0));

struct aoc_route_vol {
	unsigned int channels;		/* amplifiers this route drives */
	unsigned int max;
};

static const struct aoc_route_vol aoc_vol_earpiece = {
	.channels = 1,
	.max = AOC_AMP_VOL_EARPIECE_MAX,
};

static const struct aoc_route_vol aoc_vol_speaker = {
	.channels = 2,
	.max = AOC_AMP_VOL_SPEAKER_MAX,
};

/*
 * An amplifier's volume is its own control's; go through it rather than behind
 * it.
 */
static int aoc_amp_vol_rw(struct snd_soc_card *card, unsigned int amp,
			  long *val, bool write)
{
	struct snd_ctl_elem_value uv = { };
	struct snd_kcontrol *kctl;
	int ret;

	kctl = snd_soc_card_get_kcontrol(card, aoc_amp_vol_ctl[amp]);
	if (!kctl)
		return -ENODEV;

	if (write) {
		uv.value.integer.value[0] = *val;
		return kctl->put(kctl, &uv);
	}

	ret = kctl->get(kctl, &uv);
	if (ret < 0)
		return ret;
	*val = uv.value.integer.value[0];
	return 0;
}

static int aoc_route_vol_info(struct snd_kcontrol *kc,
			      struct snd_ctl_elem_info *uinfo)
{
	const struct aoc_route_vol *v = (const void *)kc->private_value;

	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = v->channels;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = v->max;
	return 0;
}

static int aoc_route_vol_get(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *uc)
{
	const struct aoc_route_vol *v = (const void *)kc->private_value;
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	unsigned int i;
	int ret;

	for (i = 0; i < v->channels; i++) {
		long val;

		ret = aoc_amp_vol_rw(card, i, &val, false);
		if (ret)
			return ret;

		/*
		 * The amplifier can be louder than this route is allowed to be.
		 */
		uc->value.integer.value[i] = min_t(long, val, v->max);
	}
	return 0;
}

static int aoc_route_vol_put(struct snd_kcontrol *kc,
			     struct snd_ctl_elem_value *uc)
{
	const struct aoc_route_vol *v = (const void *)kc->private_value;
	struct snd_soc_card *card = snd_kcontrol_chip(kc);
	int ret, changed = 0;
	unsigned int i;
	long val;

	for (i = 0; i < v->channels; i++) {
		val = uc->value.integer.value[i];
		if (val < 0 || val > v->max)
			return -EINVAL;

		ret = aoc_amp_vol_rw(card, i, &val, true);
		if (ret < 0)
			return ret;
		changed |= ret;
	}

	/* The earpiece is the left amplifier alone: silence the right. */
	if (v->channels == 1) {
		val = 0;
		ret = aoc_amp_vol_rw(card, 1, &val, true);
		if (ret < 0)
			return ret;
		changed |= ret;
	}
	return changed;
}

static const struct snd_kcontrol_new aoc_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Capture Switch",
		.info = snd_ctl_boolean_mono_info,
		.get = aoc_mic_switch_get,
		.put = aoc_mic_switch_put,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Boost Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.info = aoc_mic_gain_info,
		.get = aoc_mic_gain_get,
		.put = aoc_mic_gain_put,
		.tlv.p = aoc_mic_boost_tlv,
		/* != the soft-gain tag */
		.private_value = AOC_PARAM_KEY_DB + 1,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Capture Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.info = aoc_mic_gain_info,
		.get = aoc_mic_gain_get,
		.put = aoc_mic_gain_put,
		.tlv.p = aoc_mic_capture_tlv,
		.private_value = AOC_PARAM_KEY_DB,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Earpiece Playback Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.info = aoc_route_vol_info,
		.get = aoc_route_vol_get,
		.put = aoc_route_vol_put,
		.tlv.p = aoc_earpiece_tlv,
		.private_value = (unsigned long)&aoc_vol_earpiece,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Playback Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.info = aoc_route_vol_info,
		.get = aoc_route_vol_get,
		.put = aoc_route_vol_put,
		.tlv.p = aoc_speaker_tlv,
		.private_value = (unsigned long)&aoc_vol_speaker,
	},
};

/* What a stream may ask of the AOC's ring. */
static const struct snd_pcm_hardware aoc_pcm_hw = {
	/* The position is only updated by the timer */
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
	.rate_min = 44100,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = AOC_PCM_BUFFER_BYTES,
	.period_bytes_min = 256,
	.period_bytes_max = 65536,
	.periods_min = 2,
	.periods_max = 64,
};

/*
 * The AOC does not interrupt as it drains a playback ring: it just moves the
 * read pointer.  Poll it, and tell the core how far it has got.
 */
static void aoc_pcm_push(struct aoc_audio_stream *s);
static void aoc_pcm_pull(struct aoc_audio_stream *s);

/*
 * snd_pcm_period_elapsed() can sleep for a nonatomic PCM, so it can't be called
 * from the timer
 */
static void aoc_pcm_period_work(struct work_struct *w)
{
	struct aoc_audio_stream *s = container_of(w, struct aoc_audio_stream,
						  period_work);

	snd_pcm_period_elapsed(s->substream);
}

static enum hrtimer_restart aoc_pcm_tick(struct hrtimer *t)
{
	struct aoc_audio_stream *s = container_of(t, struct aoc_audio_stream,
						  tick);

	if (!READ_ONCE(s->running))
		return HRTIMER_NORESTART;

	/*
	 * Refill the ring here because the work can be delayed by a write of
	 * the application
	 */
	if (s->playback)
		aoc_pcm_push(s);
	else
		aoc_pcm_pull(s);

	queue_work(system_highpri_wq, &s->period_work);

	hrtimer_forward_now(t, ns_to_ktime(s->tick_ns));

	return HRTIMER_RESTART;
}

static int aoc_pcm_open(struct snd_soc_component *comp,
			struct snd_pcm_substream *substream)
{
	bool playback = substream->stream == SNDRV_PCM_STREAM_PLAYBACK;
	struct aoc_audio *aud = substream_to_aud(substream);
	struct aoc_audio_stream *s;
	struct aoc_service *svc;
	const char *name;

	if (aoc_pcm_is_be(substream))
		return 0;

	name = playback ? AOC_PLAYBACK_SERVICE : AOC_CAPTURE_SERVICE;

	svc = aoc_service_find(aud->aoc_dev, name);
	if (!svc)
		return dev_err_probe(comp->dev, -ENODEV, "no %s service\n",
				     name);

	s = kzalloc_obj(*s);
	if (!s)
		return -ENOMEM;
	s->svc = svc;
	s->substream = substream;
	s->playback = playback;
	s->ring = aoc_service_ring_size(svc, playback);
	s->tick_ns = AOC_PCM_TICK_NS;
	s->dev = comp->dev;
	spin_lock_init(&s->ring_lock);
	/* The refill has a deadline, so don't defer it to the softirq */
	hrtimer_setup(&s->tick, aoc_pcm_tick, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_HARD);
	INIT_WORK(&s->period_work, aoc_pcm_period_work);
	s->source = playback ? AOC_PLAYBACK_SOURCE : AOC_CAPTURE_SOURCE;
	substream->runtime->private_data = s;

	snd_soc_set_runtime_hwparams(substream, &aoc_pcm_hw);

	/* The timer has to be able to resolve a period */
	return snd_pcm_hw_constraint_minmax(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIOD_TIME,
					    AOC_PCM_TICK_NS / NSEC_PER_USEC,
					    UINT_MAX);
}

static int aoc_pcm_close(struct snd_soc_component *comp,
			 struct snd_pcm_substream *substream)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;

	if (s) {
		hrtimer_cancel(&s->tick);
		disable_work_sync(&s->period_work);
		kfree(s);
		substream->runtime->private_data = NULL;
	}
	return 0;
}

static int aoc_pcm_new(struct snd_soc_component *comp,
		       struct snd_soc_pcm_runtime *rtd)
{
	if (rtd->dai_link->no_pcm)
		return 0;

	/*
	 * The PCM buffer is a plain staging buffer; .ack copies it to the ring.
	 */
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC,
				       comp->dev, AOC_PCM_BUFFER_BYTES,
				       AOC_PCM_BUFFER_BYTES);
	return 0;
}

static int aoc_pcm_prepare(struct snd_soc_component *comp,
			   struct snd_pcm_substream *substream)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;

	if (aoc_pcm_is_be(substream))
		return 0;

	/*
	 * The trigger callback can't wait for the timer and the work. A late
	 * one would report a wrong position after the stream is prepared again.
	 */
	hrtimer_cancel(&s->tick);
	cancel_work_sync(&s->period_work);

	s->base = aoc_service_progress(s->svc, s->playback);
	s->pushed = 0;
	dev_dbg(s->dev, "prepare: base %u buffer %lu period %lu\n",
		s->base, substream->runtime->buffer_size,
		substream->runtime->period_size);
	return 0;
}

/*
 * The application committed frames up to appl_ptr; hand the new ones to the
 * ring.
 */
/*
 * Called for each write and by the timer, because the ring is smaller than a
 * period
 */
static void aoc_pcm_push(struct aoc_audio_stream *s)
{
	struct snd_pcm_runtime *rt = s->substream->runtime;
	snd_pcm_uframes_t appl;
	unsigned long flags;

	if (!s->playback)
		return;

	/* The ack callback and the timer both write to the ring */
	spin_lock_irqsave(&s->ring_lock, flags);
	appl = READ_ONCE(rt->control->appl_ptr);
	while (s->pushed < appl) {
		snd_pcm_uframes_t off = s->pushed % rt->buffer_size;
		snd_pcm_uframes_t n = min_t(snd_pcm_uframes_t, appl - s->pushed,
					    rt->buffer_size - off);
		int nbytes = frames_to_bytes(rt, n);
		int w = aoc_service_write(s->svc,
					  rt->dma_area +
						  frames_to_bytes(rt, off),
					  nbytes);

		/* full: the AOC has not read on */
		if (w <= 0)
			break;
		s->pushed += bytes_to_frames(rt, w);
		if (w < nbytes)
			break;
	}
	spin_unlock_irqrestore(&s->ring_lock, flags);
	dev_dbg(s->dev, "push: appl %lu pushed %lu\n",
		(unsigned long)appl, s->pushed);
}

/* Copy the recorded data. There is no ack callback for recording. */
static void aoc_pcm_pull(struct aoc_audio_stream *s)
{
	struct snd_pcm_runtime *rt = s->substream->runtime;

	if (s->playback)
		return;

	while (aoc_service_can_read(s->svc)) {
		snd_pcm_uframes_t off = s->pushed % rt->buffer_size;
		int room = frames_to_bytes(rt, rt->buffer_size - off);
		int r = aoc_service_read(s->svc,
					 rt->dma_area +
						 frames_to_bytes(rt, off),
					 room);

		if (r <= 0)
			break;
		s->pushed += bytes_to_frames(rt, r);
	}
}

static int aoc_pcm_ack(struct snd_soc_component *comp,
		       struct snd_pcm_substream *substream)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;

	if (aoc_pcm_is_be(substream))
		return 0;

	aoc_pcm_push(s);
	return 0;
}

static snd_pcm_uframes_t aoc_pcm_pointer(struct snd_soc_component *comp,
					 struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *rt = substream->runtime;
	struct aoc_audio_stream *s = rt->private_data;
	u32 taken, pos, hold;
	u32 buf_bytes;

	buf_bytes = frames_to_bytes(rt, rt->buffer_size);

	/* Capture position is what we have moved into the buffer ourselves. */
	if (!s->playback)
		return s->pushed % rt->buffer_size;

	taken = aoc_service_progress(s->svc, s->playback) - s->base;
	/*
	 * The firmware takes a whole ring when it starts, which looks like an
	 * underrun. Report the position one period late to avoid that.
	 */
	hold = frames_to_bytes(rt, rt->period_size);
	pos = taken > hold ? taken - hold : 0;
	dev_dbg(s->dev,
		"pointer: taken %u ring %u played %u -> %lu of %lu, hw %lu pushed %lu\n",
		taken, s->ring, pos,
		(unsigned long)bytes_to_frames(rt, pos % buf_bytes),
		rt->buffer_size, (unsigned long)READ_ONCE(rt->status->hw_ptr),
		s->pushed);
	return bytes_to_frames(rt, pos % buf_bytes);
}

/* Program the AOC endpoint before it is started, from the negotiated format. */
static int aoc_pcm_hw_params(struct snd_soc_component *comp,
			     struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;
	struct aoc_audio *aud = substream_to_aud(substream);
	int ret;

	if (aoc_pcm_is_be(substream))
		return 0;

	if (!s->playback) {
		ret = aoc_audio_mic_setup(aud, s->source,
					  params_channels(params),
					  params_rate(params),
					  params_width(params),
					  params_buffer_bytes(params),
					  params_period_bytes(params));
		if (ret)
			dev_err(comp->dev, "mic setup failed: %d\n", ret);
		return ret;
	}

	/* The timer runs once for each period, as an interrupt would */
	s->tick_ns = max_t(u64, div_u64((u64)params_period_size(params) *
					NSEC_PER_SEC, params_rate(params)),
			   NSEC_PER_MSEC);

	/*
	 * A stream describes its ring to the AOC before anything is bound to
	 * it.
	 */
	ret = aoc_audio_ep_setup(aud, s->source, params_channels(params),
				 params_rate(params), params_width(params),
				 params_buffer_bytes(params),
				 params_period_bytes(params));
	if (ret) {
		dev_err(comp->dev, "endpoint setup failed: %d\n", ret);
		return ret;
	}

	/*
	 * This starts the bit clock, which the amplifiers need before the
	 * trigger
	 */
	ret = aoc_audio_bind(aud, s->source, AOC_SINK_SPEAKER, true);
	if (ret) {
		dev_err(comp->dev, "speaker bind failed: %d\n", ret);
		return ret;
	}

	/* Set the full volume, the default is low */
	ret = aoc_audio_out_volume(aud, s->source, AOC_SINK_SPEAKER,
				   AOC_SPEAKER_VOLUME_MAX);
	if (ret)
		dev_err(comp->dev, "speaker volume set failed: %d\n", ret);
	return ret;
}

static int aoc_pcm_hw_free(struct snd_soc_component *comp,
			   struct snd_pcm_substream *substream)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;
	struct aoc_audio *aud = substream_to_aud(substream);

	if (aoc_pcm_is_be(substream) || !s->playback)
		return 0;

	return aoc_audio_bind(aud, s->source, AOC_SINK_SPEAKER, false);
}

/* Start/stop the AOC pulling from the ring (the dai link is nonatomic). */
static int aoc_pcm_trigger(struct snd_soc_component *comp,
			   struct snd_pcm_substream *substream, int cmd)
{
	struct aoc_audio_stream *s = substream->runtime->private_data;
	struct aoc_audio *aud = substream_to_aud(substream);
	bool on;
	int ret;

	if (aoc_pcm_is_be(substream))
		return 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		on = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		on = false;
		break;
	default:
		return -EINVAL;
	}

	if (on) {
		WRITE_ONCE(s->running, true);
		hrtimer_start(&s->tick, ns_to_ktime(s->tick_ns),
			      HRTIMER_MODE_REL_HARD);
	} else {
		WRITE_ONCE(s->running, false);
		hrtimer_try_to_cancel(&s->tick);
	}

	/* Capture starts/stops the mics; playback's route is already up. */
	if (!s->playback)
		ret = aoc_audio_mic(aud, on);
	else
		ret = aoc_audio_source(aud, s->source, on);

	dev_dbg(comp->dev, "%s %s: %d\n", s->playback ? "playback" : "capture",
		on ? "start" : "stop", ret);
	return ret;
}

static const struct snd_soc_component_driver aoc_component = {
	.name = "aoc-pcm",
	/* Honour each dai_link's .id as its PCM device number. */
	.use_dai_pcm_id = 1,
	.open = aoc_pcm_open,
	.close = aoc_pcm_close,
	.pcm_new = aoc_pcm_new,
	.hw_params = aoc_pcm_hw_params,
	.hw_free = aoc_pcm_hw_free,
	.prepare = aoc_pcm_prepare,
	.trigger = aoc_pcm_trigger,
	.ack = aoc_pcm_ack,
	.pointer = aoc_pcm_pointer,
};

/* Used by the back end and by the link of a call */
static int aoc_amps_hw_params(struct snd_soc_pcm_runtime *rtd,
			      struct snd_pcm_hw_params *params)
{
	unsigned int bclk = params_rate(params) * AOC_TDM0_SLOTS *
			    AOC_TDM0_SLOT_WIDTH;
	struct snd_soc_dai *codec_dai;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		/*
		 * The device tree lists the left amplifier first. The other
		 * slot goes to the second channel, which the firmware of the
		 * amplifier needs.
		 */
		unsigned int slot = i % AOC_TDM0_CHANNELS;
		unsigned int rx_slot[2] = { slot, !slot };

		/* The amplifiers get their clock from the bit clock */
		ret = snd_soc_component_set_sysclk(codec_dai->component,
						   CS35L41_CLKID_SCLK, 0, bclk,
						   SND_SOC_CLOCK_IN);
		if (ret)
			return ret;

		ret = snd_soc_dai_set_sysclk(codec_dai, CS35L41_CLKID_SCLK,
					     bclk, SND_SOC_CLOCK_IN);
		if (ret)
			return ret;

		ret = snd_soc_dai_set_channel_map(codec_dai, 0, NULL,
						  ARRAY_SIZE(rx_slot), rx_slot);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * The samples of a call stay in the coprocessor. DAPM runs these callbacks when
 * the path to the amplifiers is complete.
 */
static int aoc_voice_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct aoc_audio *aud = substream_to_aud(substream);
	int ret;

	/* The amplifiers hear what they hear for a stream. */
	ret = aoc_amps_hw_params(snd_soc_substream_to_rtd(substream), params);
	if (ret)
		return ret;

	ret = aoc_voice_replay_pre(aud);
	if (ret)
		return ret;

	/* The DSP wants a mic source live before it will bind the sink. */
	aud->voice_mic_on = true;
	ret = aoc_voice_mic_set(aud, !aud->mic_muted);
	if (ret) {
		dev_err(dai->dev, "call mic start failed: %d\n", ret);
		goto err_mic;
	}

	ret = aoc_audio_bind(aud, AOC_SRC_TELEPHONY_DOWNLINK, AOC_SINK_SPEAKER,
			     true);
	if (ret) {
		dev_err(dai->dev, "speaker bind failed: %d\n", ret);
		goto err_bind;
	}

	/* cntr 191-192: the input-channel pair Android sends after the bind. */
	ret = aoc_voice_replay_post_bind(aud);
	if (ret)
		goto err_post;

	/*
	 * This can't be in the prepare callback, which is skipped for the CPU
	 * side of a codec-to-codec link
	 */
	ret = aoc_audio_modem(aud, true);
	if (ret) {
		dev_err(dai->dev, "modem start failed: %d\n", ret);
		goto err_post;
	}

	ret = aoc_audio_set_param(aud, AOC_TELEPHONY_SINK_BLOCK,
				  AOC_TELEPHONY_COMPONENT_POST,
				  AOC_TELEPHONY_BLOCK_KEY, 0);
	if (ret)
		goto err_modem;

	return 0;

err_modem:
	aoc_audio_modem(aud, false);
err_post:
	aoc_audio_bind(aud, AOC_SRC_TELEPHONY_DOWNLINK, AOC_SINK_SPEAKER,
		       false);
err_bind:
	aud->voice_mic_on = false;
	aoc_voice_mic_set(aud, false);
	goto err_teardown;
err_mic:
	aud->voice_mic_on = false;
err_teardown:
	aoc_voice_replay_teardown(aud);
	aoc_audio_dsp_mode(aud, AOC_DSP_MODE_AMBIENT);
	return ret;
}

/* Reverse of the bring-up: the modem first, then the sink, then its mic. */
static int aoc_voice_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct aoc_audio *aud = substream_to_aud(substream);
	int ret, err;

	ret = aoc_audio_modem(aud, false);

	err = aoc_audio_bind(aud, AOC_SRC_TELEPHONY_DOWNLINK, AOC_SINK_SPEAKER,
			     false);
	if (err && !ret)
		ret = err;

	aud->voice_mic_on = false;
	err = aoc_voice_mic_set(aud, false);
	if (err && !ret)
		ret = err;

	aoc_voice_replay_teardown(aud);
	aoc_audio_dsp_mode(aud, AOC_DSP_MODE_AMBIENT);
	return ret;
}

static const struct snd_soc_dai_ops aoc_voice_dai_ops = {
	.hw_params = aoc_voice_hw_params,
	.hw_free = aoc_voice_hw_free,
};

static struct snd_soc_dai_driver aoc_dais[] = {
	{
		.name = "aoc-fe",
		.playback = {
			.stream_name = "AOC Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		/* A DAI can only be part of one link */
		.name = "aoc-fe-cap",
		.capture = {
			.stream_name = "AOC Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		/*
		 * The CPU side of a codec-to-codec link needs the capture
		 * direction
		 */
		.name = "aoc-voice",
		.capture = {
			.stream_name = "AOC Voice",
			/* The wire's frame, not what the CP decodes to. */
			.channels_min = AOC_TDM0_CHANNELS,
			.channels_max = AOC_TDM0_CHANNELS,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = AOC_TDM0_FMTBIT,
		},
		.ops = &aoc_voice_dai_ops,
	},
	{
		/* The firmware controls this port, so the DAI needs no ops */
		.name = "aoc-tdm0",
		.playback = {
			.stream_name = "TDM_0_RX Playback",
			.channels_min = AOC_TDM0_CHANNELS,
			.channels_max = AOC_TDM0_CHANNELS,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S24_LE,
		},
	},
};

/* The switch that opens a call, which is all user space has to set. */
static const struct snd_kcontrol_new aoc_voice_enable_ctl =
	SOC_DAPM_SINGLE_VIRT("Switch", 1);

/* A call has no stream, so DAPM turns the path on with a switch */
static const struct snd_soc_dapm_widget aoc_dapm_widgets[] = {
	SND_SOC_DAPM_LINE("Modem Downlink", NULL),
	SND_SOC_DAPM_SWITCH("Call Downlink", SND_SOC_NOPM, 0, 0,
			    &aoc_voice_enable_ctl),
};

static const struct snd_soc_dapm_route aoc_dapm_routes[] = {
	/* The ring the AP writes, out over the TDM the AOC clocks. */
	{ "TDM_0_RX Playback", NULL, "AOC Playback" },
	/* A call, to the same amplifiers over the same wire, with no ring. */
	{ "Call Downlink", "Switch", "Modem Downlink" },
	{ "AOC Voice", NULL, "Call Downlink" },
};

/* The format on the wire is always the same */
static int aoc_tdm0_fixup(struct snd_soc_pcm_runtime *rtd,
			  struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate =
		hw_param_interval(params, SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels =
		hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = AOC_TDM0_RATE;
	rate->max = AOC_TDM0_RATE;
	channels->min = AOC_TDM0_CHANNELS;
	channels->max = AOC_TDM0_CHANNELS;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, AOC_TDM0_FORMAT);
	return 0;
}

static int aoc_tdm0_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	return aoc_amps_hw_params(snd_soc_substream_to_rtd(substream), params);
}

static const struct snd_soc_ops aoc_tdm0_ops = {
	.hw_params = aoc_tdm0_hw_params,
};

/* The CPU DAI each link names.  Resolved onto aoc_audio::cpus at probe. */
static const char * const aoc_cpu_dai_names[AOC_LINK_COUNT] = {
	[AOC_LINK_PLAYBACK]	= "aoc-fe",
	[AOC_LINK_CAPTURE]	= "aoc-fe-cap",
	[AOC_LINK_VOICE]	= "aoc-voice",
	[AOC_LINK_TDM0]		= "aoc-tdm0",
};

/* The format on the wire during a call */
static const struct snd_soc_pcm_stream aoc_voice_c2c_params = {
	.formats = AOC_TDM0_FMTBIT,
	.rate_min = AOC_TDM0_RATE,
	.rate_max = AOC_TDM0_RATE,
	.channels_min = AOC_TDM0_CHANNELS,
	.channels_max = AOC_TDM0_CHANNELS,
};

static const struct snd_soc_dai_link aoc_dai_link_tmpl[AOC_LINK_COUNT] = {
	{
		.name = "aoc-playback0",
		.stream_name = "aoc-playback0",
		.id = 0,
		.num_cpus = 1,
		.codecs = &snd_soc_dummy_dlc,
		.num_codecs = 1,
		.num_platforms = 1,
		.dynamic = 1,
		.playback_only = 1,
		/*
		 * control commands round-trip to the AOC, so the trigger must
		 * sleep
		 */
		.nonatomic = true,
	},
	{
		/* Recording needs no back end */
		.name = "aoc-capture0",
		.stream_name = "aoc-capture0",
		.id = 1,
		.num_cpus = 1,
		.codecs = &snd_soc_dummy_dlc,
		.num_codecs = 1,
		.num_platforms = 1,
		.capture_only = 1,
		.nonatomic = true,
	},
	{
		/* A call is a codec-to-codec link, so it has no PCM device */
		.name = "aoc-voice",
		.stream_name = "aoc-voice",
		/*
		 * Internal now, but keep the vendor's telephony device number.
		 */
		.id = 4,
		.num_cpus = 1,
		/* .codecs comes from the device tree: the amplifiers */
		.num_platforms = 1,
		.c2c_params = &aoc_voice_c2c_params,
		.num_c2c_params = 1,
		.playback_only = 1,
		.dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		/* A call is not a stream and does not stop for a suspend. */
		.ignore_suspend = 1,
		/*
		 * the AOC's commands round-trip, and the amplifiers are on SPI
		 */
		.nonatomic = true,
	},
	{
		.name = "aoc-tdm0",
		.stream_name = "TDM_0_RX Playback",
		.num_cpus = 1,
		/* .codecs comes from the device tree: the amplifiers */
		.no_pcm = 1,
		.playback_only = 1,
		.dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
			   SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = aoc_tdm0_fixup,
		.ops = &aoc_tdm0_ops,
		/* the amplifiers are on SPI, so configuring them sleeps */
		.nonatomic = true,
	},
};

/* Fail if a component is not bound, or opening the PCM device would crash */
static int aoc_card_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *dai;
	int i, ret = 0;

	for_each_card_rtds(card, rtd) {
		bool unbound = false;

		/* The component of a dummy DAI has no card */
		for_each_rtd_cpu_dais(rtd, i, dai)
			if (!snd_soc_dai_is_dummy(dai) &&
			    (!dai->component || !dai->component->card))
				unbound = true;
		for_each_rtd_codec_dais(rtd, i, dai)
			if (!snd_soc_dai_is_dummy(dai) &&
			    (!dai->component || !dai->component->card))
				unbound = true;

		if (unbound) {
			dev_err(card->dev, "%s: bound to no card\n",
				rtd->dai_link->name);
			ret = -ENODEV;
		}
	}

	return ret;
}

static int aoc_audio_probe(struct platform_device *pdev)
{
	struct platform_device *aoc_pdev;
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct aoc_audio *aud;
	unsigned int i;
	int ret;

	aud = devm_kzalloc(dev, sizeof(*aud), GFP_KERNEL);
	if (!aud)
		return -ENOMEM;

	/* The AOC that owns the audio services; defer until it is up. */
	np = of_parse_phandle(dev->of_node, "aoc", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no aoc phandle\n");
	aoc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!aoc_pdev)
		return -EPROBE_DEFER;
	aud->aoc_dev = &aoc_pdev->dev;
	if (!aud->aoc_dev->driver) {
		put_device(aud->aoc_dev);
		return -EPROBE_DEFER;
	}
	mutex_init(&aud->cmd_lock);
	init_completion(&aud->cmd_done);
	aud->mic_hw_gain_cb = AOC_MIC_HW_GAIN_CB;
	aud->mic_soft_gain_db = AOC_MIC_REC_SOFT_GAIN_DB;
	aud->ctrl = aoc_service_find(aud->aoc_dev, AOC_OUTPUT_CTRL_SERVICE);
	if (aud->ctrl)
		aoc_service_set_handler(aud->ctrl, aoc_audio_ctrl_isr, aud);
	else
		dev_warn(dev, "no %s service; playback trigger will fail\n",
			 AOC_OUTPUT_CTRL_SERVICE);

	aud->ctrl_in = aoc_service_find(aud->aoc_dev, AOC_INPUT_CTRL_SERVICE);
	if (aud->ctrl_in)
		aoc_service_set_handler(aud->ctrl_in, aoc_audio_ctrl_isr, aud);
	else
		dev_warn(dev, "no %s service; capture will fail\n",
			 AOC_INPUT_CTRL_SERVICE);

	ret = devm_snd_soc_register_component(dev, &aoc_component, aoc_dais,
					      ARRAY_SIZE(aoc_dais));
	if (ret) {
		dev_err_probe(dev, ret, "cannot register component\n");
		goto err_put;
	}

	/* Each card needs its own copy of the links */
	memcpy(aud->links, aoc_dai_link_tmpl, sizeof(aud->links));
	aud->platform.of_node = dev->of_node;
	for (i = 0; i < AOC_LINK_COUNT; i++) {
		aud->cpus[i].dai_name = aoc_cpu_dai_names[i];
		aud->cpus[i].of_node = dev->of_node;
		aud->links[i].cpus = &aud->cpus[i];
		if (aud->links[i].num_platforms)
			aud->links[i].platforms = &aud->platform;
	}

	/* The amplifiers are used by streams and by calls */
	np = of_get_child_by_name(dev->of_node, "speakers");
	if (!np) {
		ret = dev_err_probe(dev, -EINVAL, "no speakers node\n");
		goto err_put;
	}
	for (i = 0; i < AOC_LINK_COUNT; i++) {
		if (i != AOC_LINK_VOICE && i != AOC_LINK_TDM0)
			continue;
		ret = snd_soc_of_get_dai_link_codecs(dev, np, &aud->links[i]);
		if (ret)
			break;
	}
	of_node_put(np);
	if (ret) {
		dev_err_probe(dev, ret, "cannot resolve the speaker codecs\n");
		goto err_put;
	}

	aud->card.name = "aoc-audio";
	aud->card.owner = THIS_MODULE;
	aud->card.dev = dev;
	aud->card.dai_link = aud->links;
	aud->card.num_links = AOC_LINK_COUNT;
	aud->card.dapm_widgets = aoc_dapm_widgets;
	aud->card.num_dapm_widgets = ARRAY_SIZE(aoc_dapm_widgets);
	aud->card.dapm_routes = aoc_dapm_routes;
	aud->card.num_dapm_routes = ARRAY_SIZE(aoc_dapm_routes);
	aud->card.controls = aoc_controls;
	aud->card.num_controls = ARRAY_SIZE(aoc_controls);
	aud->card.late_probe = aoc_card_late_probe;

	ret = devm_snd_soc_register_card(dev, &aud->card);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register card\n");
		goto err_put;
	}
	return 0;

err_put:
	put_device(aud->aoc_dev);
	return ret;
}

static void aoc_audio_remove(struct platform_device *pdev)
{
	struct snd_soc_card *card = platform_get_drvdata(pdev);
	struct aoc_audio *aud;

	aud = container_of(card, struct aoc_audio, card);
	if (aud->ctrl)
		aoc_service_set_handler(aud->ctrl, NULL, NULL);
	if (aud->ctrl_in)
		aoc_service_set_handler(aud->ctrl_in, NULL, NULL);
	put_device(aud->aoc_dev);
}

static const struct of_device_id aoc_audio_of_match[] = {
	{ .compatible = "google,aoc-sound" },
	{}
};
MODULE_DEVICE_TABLE(of, aoc_audio_of_match);

static struct platform_driver aoc_audio_driver = {
	.probe = aoc_audio_probe,
	.remove = aoc_audio_remove,
	.driver = {
		.name = "aoc-audio",
		.of_match_table = aoc_audio_of_match,
	},
};
module_platform_driver(aoc_audio_driver);

MODULE_DESCRIPTION("Google AOC ASoC platform and card");
MODULE_AUTHOR("Trijal Saha <trijalsaha2012@gmail.com>");
MODULE_LICENSE("GPL");
