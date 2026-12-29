// SPDX-License-Identifier: GPL-2.0-only
/*
 * AoC USF sensor framework -> IIO bridge.
 *
 * Bridges the sensors hosted by the AoC USF (Unified Sensor Framework)
 * firmware to Linux IIO. Once the AoC sensor registry is loaded this driver
 * enumerates the sensors over the com.google.usf AOCC channel and exposes them
 * as IIO devices. This is the data-plane half described in
 * docs/subsystems/sensors/reference/usf-iio-bridge.md.
 *
 * The registry comes from the firmware search path, fetched by the enumeration
 * work below, which retries for long enough to outlast the switch to the real
 * root - so nothing in userspace has to sequence it, and enumeration starts at
 * probe. The "enumerate" sysfs attribute retriggers it, and autopoll=0 holds it
 * back for a platform whose userspace would rather own the timing.
 */

#define pr_fmt(fmt) "usf-iio: " fmt

#include <linux/backlight.h>
#include <linux/ctype.h>
#include <linux/devm-helpers.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>

#include <linux/soc/google/aoc.h>

#include <linux/soc/google/usf.h>

/*
 * Bootstrap retry cadence.  The fast phase covers the ordinary case, where the
 * AoC is still coming up.  Past that the usual reason is that the registry
 * scripts are not reachable yet -- they live in the firmware search path, which
 * on a built-in driver means waiting for the real root to be mounted -- so back
 * off and keep trying for long enough to outlast a switch_root rather than
 * giving up while the files are about to appear.
 */
#define USF_RETRY_MS		1000	/* fast phase cadence */
#define USF_RETRY_SLOW_MS	10000	/* once the fast phase is spent */
#define USF_FAST_RETRIES	15	/* ~15 s before backing off */
#define USF_MAX_RETRIES		75	/* ~10 min in total */

/*
 * The sensors that the firmware works out from others are listed later than
 * the chips, so look for them again, but not for ever if there are none.
 */
#define USF_LATE_MS		1000
#define USF_LATE_TRIES		30

#define USF_LIST_MAX		64	/* enumerated sensor handles */
#define USF_MAX_DEV		12	/* max IIO devices registered */

/*
 * The bridge asks for USF_MODE_FUSED for every sensor it exposes. The
 * downstream HAL distinguishes USF_MODE_PHYSICAL for on-chip parts, but the
 * fused mode streams them all correctly and is what this driver was validated
 * with; the distinction only matters for wake-up gestures, which are not IIO.
 */
#define USF_IIO_MODE		USF_MODE_FUSED

/* How long a stream started by a one-shot read outlives the last such read. */
#define USF_RAW_IDLE_MS		5000
/* How long a one-shot read waits for a stream it started to deliver. */
#define USF_RAW_WAIT_MS		300

/*
 * The proximity sensor reports a distance, and only ever one of two: this when
 * nothing is there, and 0 when something is.
 */
#define USF_PROX_RANGE		5
#define USF_PROX_NEAR_LEVEL	3

/*
 * How often to look for a new brightness while a sensor below the panel runs,
 * and the rate of the panel's sync signal, which these sensors measure by.
 */
#define USF_DISPLAY_MS		1000
#define USF_DISPLAY_SYNC_HZ	120

/* After so many failures in a row, wait longer and longer between the tries */
#define USF_DISPLAY_RETRY_MS	500
#define USF_DISPLAY_FAILS	3
#define USF_DISPLAY_SLOW_MS	30000

static bool autopoll = true;
module_param(autopoll, bool, 0644);
MODULE_PARM_DESC(autopoll,
		 "enumerate sensors at probe (default); clear to wait for the sysfs poke instead");

static char *sensor = "";
module_param(sensor, charp, 0644);
MODULE_PARM_DESC(sensor,
		 "if set, only expose USF sensors whose name contains this substring (default: all supported)");

static int rate = 50;
module_param(rate, int, 0644);
MODULE_PARM_DESC(rate,
		 "initial sampling rate in Hz; per-device sampling_frequency overrides it (AoC caps per sensor)");

struct usf_sensor;

struct usf_iio {
	struct device *dev;
	struct device *aoc_dev;
	struct delayed_work enum_work;
	unsigned int retries;
	bool enumerated;
	unsigned int late_tries;
	bool info_failed;	/* a sensor did not say what it is */
	u32 found;		/* bits of usf_type_maps that were listed */
	u32 seen[USF_LIST_MAX];	/* handles that were looked at */
	int nseen;

	/* AOCC transport + USF request/response (drivers/soc/google/aoc). */
	struct usf_session *usf;

	/*
	 * Serialises this driver's stream transitions, so two of them cannot
	 * race into leaving the AoC streaming a sampling_id nothing stops
	 * again. The session has its own lock for the
	 * wire, which says nothing about the order of *our* state changes.
	 */
	struct mutex stream_lock;

	/* Registered IIO devices, one per exposed sensor. */
	struct usf_sensor *sensors[USF_MAX_DEV];
	int nsensors;
	spinlock_t sample_lock;	/* fences sample push/lookup vs buffer teardown */
	bool ts_logged;		/* one-shot log of the first timestamp mapping */

	/* What the sensors below the panel have to know about it */
	struct drm_panel_follower follower;
	struct delayed_work display_work;
	bool panel_on;
	atomic_t panel_changed;
	unsigned int display_fails;
	unsigned long display_retry;	/* jiffies, not before this */
	bool told_on;
	u32 told_level;
	u32 told_glow;
	u32 glow;		/* light of the panel in the sensor */
	u32 luma;		/* brightness of the picture above it */
};

/* Per-IIO-device state (in iio_priv). */
struct usf_sensor {
	struct usf_iio *usf;
	struct iio_dev *indio;	/* owning IIO device */
	char usf_name[USF_NAME_MAX];
	u32 handle;		/* USF sensor handle (dst for CreateSampling) */
	u32 client_id;		/* AP-chosen opaque id echoed in samples */
	u32 sampling_id;	/* live stream id (0 = not streaming) */

	/*
	 * One AoC stream serves both the buffer and one-shot reads, and runs
	 * while either wants it. Written under stream_lock; buffer_on is also
	 * written under sample_lock, which is what lets the sample path test it.
	 */
	bool buffer_on;
	bool raw_on;
	bool sleep_paused;	/* held off for system sleep */
	bool below_panel;	/* depends on the light of the panel */
	unsigned long raw_last_read;	/* jiffies */
	struct delayed_work raw_idle_work;
	wait_queue_head_t sample_wq;	/* woken on every sample */

	int samp_freq;		/* requested rate in Hz (sampling_frequency) */
	u8 ndata;		/* data channels (1 scalar, 3 vector) */
	bool is_distance;	/* report USF_PROX_RANGE minus the value */

	/*
	 * Scale: samples quantise to raw = round(value / resolution), so raw is
	 * a native-unit LSB count and IIO SCALE carries the resolution (folded
	 * with the Android->IIO unit factor). res_q = resolution << USF_SCALE_Q;
	 * 0 means the firmware gave no resolution -> micro-unit fallback.
	 */
	u64 res_q;
	u64 scale_nano;		/* IIO_CHAN_INFO_SCALE in nano units */

	/*
	 * Most recent sample, for IIO_CHAN_INFO_RAW. The AoC pushes on change
	 * rather than at samp_freq -- the ALS can go seconds between samples --
	 * so a one-shot read has nothing to wait for. Cache what the stream
	 * last gave us instead. Written under sample_lock.
	 */
	s32 last[3];
	bool have_last;
	bool dcount_logged;	/* one-shot report of the firmware's value count */
};

/*
 * How the sensor frame sits in the device frame.
 *
 * The AoC reports every sensor in the Android device frame, and that frame sits
 * half a turn about Z from the one Linux orientation consumers assume, so
 * samples taken at face value put every rotation upside down - portrait and
 * landscape alike, both ways round.
 *
 * This is a property of the AoC's reporting convention, not of where any one
 * board puts its IMU: the AoC has already corrected for that by the time a
 * sample reaches the AP, and it reports the same frame on every device that
 * runs it. So it belongs here rather than in a per-board DT mount-matrix.
 */
static const struct iio_mount_matrix usf_mount_matrix = {
	.rotation = {
		"-1", "0", "0",
		"0", "-1", "0",
		"0", "0", "1",
	},
};

static const struct iio_mount_matrix *
usf_get_mount_matrix(const struct iio_dev *indio_dev,
		     const struct iio_chan_spec *chan)
{
	return &usf_mount_matrix;
}

/*
 * IIO_SHARED_BY_TYPE names the attribute in_<type>_mount_matrix, which is
 * where userspace looks for it. Only the three-axis sensors have a frame to
 * describe, so the scalar channels do not carry it.
 */
static const struct iio_chan_spec_ext_info usf_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, usf_get_mount_matrix),
	{ }
};

/* Fixed-point fraction bits for the resolution divisor (res_q). */
#define USF_SCALE_Q	30
#define USF_NANO	1000000000ULL

/* Forced scan masks (all data channels; timestamp is tracked separately). */
static const unsigned long usf_scan_masks_3axis[] = { GENMASK(2, 0), 0 };
static const unsigned long usf_scan_masks_scalar[] = { BIT(0), 0 };
static const unsigned long usf_scan_masks_2axis[] = { GENMASK(1, 0), 0 };

/*
 * Sample axes arrive as f32 in Android sensor units. The data path quantises
 * each to raw = round(value / resolution) as an s32, and IIO SCALE = resolution
 * (times the Android->IIO unit factor), so the value is recovered as raw*SCALE
 * without the fixed-1e-6 saturation that clipped high-range sensors (ALS, mag).
 */
#define USF_AXIS(_type, _mod, _idx) {				\
	.type = _type,						\
	.modified = 1,						\
	.channel2 = IIO_MOD_##_mod,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.ext_info = usf_ext_info,				\
	.scan_index = _idx,					\
	.scan_type = {						\
		.sign = 's',					\
		.realbits = 32,					\
		.storagebits = 32,				\
		.endianness = IIO_LE,				\
	},							\
}
#define USF_3AXIS_CHANNELS(_type)		\
	USF_AXIS(_type, X, 0),			\
	USF_AXIS(_type, Y, 1),			\
	USF_AXIS(_type, Z, 2),			\
	IIO_CHAN_SOFT_TIMESTAMP(3)

static const struct iio_chan_spec usf_accel_channels[] = {
	USF_3AXIS_CHANNELS(IIO_ACCEL),
};
static const struct iio_chan_spec usf_gyro_channels[] = {
	USF_3AXIS_CHANNELS(IIO_ANGL_VEL),
};
static const struct iio_chan_spec usf_magn_channels[] = {
	USF_3AXIS_CHANNELS(IIO_MAGN),
};

#define USF_SCALAR_CHANNEL(_type) {				\
	.type = _type,						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = 0,					\
	.scan_type = {						\
		.sign = 's',					\
		.realbits = 32,					\
		.storagebits = 32,				\
		.endianness = IIO_LE,				\
	},							\
}
#define USF_SCALAR_CHANNELS(_type)		\
	USF_SCALAR_CHANNEL(_type),		\
	IIO_CHAN_SOFT_TIMESTAMP(1)

static const struct iio_chan_spec usf_light_channels[] = {
	USF_SCALAR_CHANNELS(IIO_LIGHT),
};

static ssize_t usf_prox_near_level(struct iio_dev *indio_dev, uintptr_t priv,
				   const struct iio_chan_spec *chan, char *buf)
{
	return sysfs_emit(buf, "%u\n", USF_PROX_NEAR_LEVEL);
}

static const struct iio_chan_spec_ext_info usf_prox_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = usf_prox_near_level,
	},
	{ }
};

/* Unitless, higher is closer: there is no scale to apply. */
static const struct iio_chan_spec usf_prox_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.ext_info = usf_prox_ext_info,
		.scan_index = 0,
		.scan_type = {
			.sign = 's',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_LE,
		},
	},
	IIO_CHAN_SOFT_TIMESTAMP(1),
};
static const struct iio_chan_spec usf_pressure_channels[] = {
	USF_SCALAR_CHANNELS(IIO_PRESSURE),
};
/*
 * A thermopile measures two things: the temperature of whatever it is pointed
 * at, and its own, which the object reading is derived against. IIO has
 * modifiers for exactly this pair, and the in-tree mlx90632 driver declares the
 * same two channels.
 */
#define USF_TEMP_CHANNEL(_mod, _idx) {				\
	.type = IIO_TEMP,					\
	.modified = 1,						\
	.channel2 = IIO_MOD_TEMP_##_mod,			\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = _idx,					\
	.scan_type = {						\
		.sign = 's',					\
		.realbits = 32,					\
		.storagebits = 32,				\
		.endianness = IIO_LE,				\
	},							\
}

static const struct iio_chan_spec usf_temp_channels[] = {
	USF_TEMP_CHANNEL(AMBIENT, 0),
	USF_TEMP_CHANNEL(OBJECT, 1),
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

/* Map a USF sensor name (substring) to an IIO device type + channels. */
static const struct usf_type_map {
	const char *match;	/* case-insensitive substring of the USF name */
	const char *iio_name;
	const struct iio_chan_spec *channels;
	int num_channels;
	int ndata;		/* data channels (1 scalar, 3 vector) */
	const unsigned long *scan_masks;
	/*
	 * Android-native -> IIO unit factor, times 1e9: SCALE(nano) =
	 * resolution * unit_nano. 1e9 = 1:1 (accel m/s^2, gyro rad/s, light
	 * lux, prox count); mag uT -> Gauss is /100; pressure hPa -> kPa is /10;
	 * temperature degC -> milli-degC is *1000, so 1e12.
	 */
	u64 unit_nano;
	bool below_panel;
	/*
	 * One more light sensor, for the brightness of the panel. A desktop may
	 * take it for the one in front, so only offer it where a board names
	 * its panel.
	 */
	bool needs_panel;
	const char *label;
} usf_type_maps[] = {
	{ "Accelerometer", "usf_accel", usf_accel_channels,
	  ARRAY_SIZE(usf_accel_channels), 3, usf_scan_masks_3axis, 1000000000ULL },
	{ "Gyroscope", "usf_gyro", usf_gyro_channels,
	  ARRAY_SIZE(usf_gyro_channels), 3, usf_scan_masks_3axis, 1000000000ULL },
	{ "Magnetometer", "usf_magn", usf_magn_channels,
	  ARRAY_SIZE(usf_magn_channels), 3, usf_scan_masks_3axis, 10000000ULL },
	{ "Ambient Light", "usf_als", usf_light_channels,
	  ARRAY_SIZE(usf_light_channels), 1, usf_scan_masks_scalar, 1000000000ULL,
	  true },
	/*
	 * Made by the firmware from the light sensors on both sides, for the
	 * brightness of the panel
	 */
	{ "Auto Brightness", "usf_auto_als", usf_light_channels,
	  ARRAY_SIZE(usf_light_channels), 1, usf_scan_masks_scalar, 1000000000ULL,
	  true, true },
	{ "Rear Light Sensor", "usf_rear_als", usf_light_channels,
	  ARRAY_SIZE(usf_light_channels), 1, usf_scan_masks_scalar, 1000000000ULL,
	  false, true, "light-rear" },
	/* "Proximity" alone also matches gesture/voice/AAD sensors; be specific */
	{ "TMD3719 Proximity", "usf_prox", usf_prox_channels,
	  ARRAY_SIZE(usf_prox_channels), 1, usf_scan_masks_scalar, 1000000000ULL,
	  true },
	{ "TMD3733 Proximity", "usf_prox", usf_prox_channels,
	  ARRAY_SIZE(usf_prox_channels), 1, usf_scan_masks_scalar, 1000000000ULL,
	  true },
	{ "Barometer", "usf_baro", usf_pressure_channels,
	  ARRAY_SIZE(usf_pressure_channels), 1, usf_scan_masks_scalar, 100000000ULL },
	/* the same sensor, named after the part rather than the function */
	{ "Pressure Sensor", "usf_baro", usf_pressure_channels,
	  ARRAY_SIZE(usf_pressure_channels), 1, usf_scan_masks_scalar, 100000000ULL },
	/*
	 * The infrared thermometer in the camera bar: a Melexis MLX90632
	 * far-infrared thermopile, which reads the temperature of whatever the
	 * phone is pointed at rather than its own package. The AoC offers it as
	 * two sensors over the one part, a default range and an extended one.
	 *
	 * Matched on the full names, because "Temperature" alone also matches
	 * the IMU's and the barometer's own die sensors, which measure
	 * something entirely different. Neither of these two names is a
	 * substring of the other, so they cannot shadow each other either.
	 */
	{ "MLX90632 FIR Extended Temperature", "usf_irtemp_ext", usf_temp_channels,
	  ARRAY_SIZE(usf_temp_channels), 2, usf_scan_masks_2axis, 1000000000000ULL },
	{ "MLX90632 FIR Temperature", "usf_irtemp", usf_temp_channels,
	  ARRAY_SIZE(usf_temp_channels), 2, usf_scan_masks_2axis, 1000000000000ULL },
};

static int usf_update_stream(struct usf_sensor *s);
static void usf_stop_sampling(struct usf_sensor *s);

/*
 * Keep the stream running for one-shot reads, starting it if need be. These
 * share the AoC stream with the buffer rather than competing for it, so any
 * number of readers can poll a sensor that something else is streaming.
 */
static int usf_raw_get(struct usf_sensor *s)
{
	struct usf_iio *usf = s->usf;
	int ret = 0;

	WRITE_ONCE(s->raw_last_read, jiffies);

	if (READ_ONCE(s->raw_on))
		return 0;

	mutex_lock(&usf->stream_lock);
	if (!s->raw_on) {
		/* Whatever an earlier stream left behind is out of date. */
		if (!s->sampling_id)
			WRITE_ONCE(s->have_last, false);
		WRITE_ONCE(s->raw_on, true);
		ret = usf_update_stream(s);
		if (ret)
			WRITE_ONCE(s->raw_on, false);
		else
			schedule_delayed_work(&s->raw_idle_work,
					      msecs_to_jiffies(USF_RAW_IDLE_MS));
	}
	mutex_unlock(&usf->stream_lock);

	return ret;
}

static void usf_raw_idle_work(struct work_struct *work)
{
	struct usf_sensor *s = container_of(to_delayed_work(work),
					    struct usf_sensor, raw_idle_work);
	struct usf_iio *usf = s->usf;
	unsigned long expires;

	mutex_lock(&usf->stream_lock);
	expires = READ_ONCE(s->raw_last_read) + msecs_to_jiffies(USF_RAW_IDLE_MS);
	if (time_before(jiffies, expires)) {
		schedule_delayed_work(&s->raw_idle_work, expires - jiffies);
	} else {
		WRITE_ONCE(s->raw_on, false);
		usf_update_stream(s);
	}
	mutex_unlock(&usf->stream_lock);
}

static int usf_read_raw(struct iio_dev *indio_dev,
			struct iio_chan_spec const *chan,
			int *val, int *val2, long mask)
{
	struct usf_sensor *s = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		int idx = chan->scan_index;
		long ret;

		if (idx < 0 || idx >= ARRAY_SIZE(s->last))
			return -EINVAL;

		/*
		 * Nothing streams until someone asks. The stream then runs on
		 * between reads: some of these sensors report only on change,
		 * so stopping after each read would mean never having a value
		 * to return.
		 */
		ret = usf_raw_get(s);
		if (ret)
			return ret;

		ret = wait_event_interruptible_timeout(s->sample_wq,
						       READ_ONCE(s->have_last),
						       msecs_to_jiffies(USF_RAW_WAIT_MS));
		if (ret < 0)
			return ret;
		if (!ret)
			return -EAGAIN;

		*val = READ_ONCE(s->last[idx]);
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE:
		/* SCALE = resolution * unit factor, discovered per sensor. */
		*val = s->scale_nano / USF_NANO;
		*val2 = s->scale_nano % USF_NANO;
		return IIO_VAL_INT_PLUS_NANO;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = s->samp_freq;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

/*
 * Set the sampling rate. The AoC picks the nearest supported ODR, so the value
 * read back is what was requested, not necessarily what streams.
 *
 * A live stream is replaced with one at the new rate. The firmware has a
 * request to retune a stream in place, but it stops sending samples after it.
 */
static int usf_write_raw(struct iio_dev *indio_dev,
			 struct iio_chan_spec const *chan,
			 int val, int val2, long mask)
{
	struct usf_sensor *s = iio_priv(indio_dev);
	struct usf_iio *usf = s->usf;
	int ret = 0;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	if (val <= 0 || val > 1000000)		/* keep period_ns >= 1000 ns */
		return -EINVAL;

	mutex_lock(&usf->stream_lock);
	if (s->samp_freq != val) {
		s->samp_freq = val;
		if (s->sampling_id) {
			usf_stop_sampling(s);
			ret = usf_update_stream(s);
		}
	}
	mutex_unlock(&usf->stream_lock);

	return ret;
}

static const struct iio_info usf_iio_info = {
	.read_raw = usf_read_raw,
	.write_raw = usf_write_raw,
};

/* Case-insensitive substring test. */
static bool usf_name_has(const char *name, const char *sub)
{
	size_t nl = strlen(name), sl = strlen(sub), i, j;

	if (!sl)
		return true;
	for (i = 0; i + sl <= nl; i++) {
		for (j = 0; j < sl; j++)
			if (tolower(name[i + j]) != tolower(sub[j]))
				break;
		if (j == sl)
			return true;
	}
	return false;
}

/*
 * IEEE-754 binary32 -> round(|value| * mul * 2^q) as a u64 magnitude, integer
 * math only (the kernel must not touch the FPU). @neg (if given) gets the sign.
 * Saturates to U64_MAX on overflow / non-finite so callers can clamp.
 */
static u64 usf_f32_scaled(u32 bits, u64 mul, unsigned int q, bool *neg)
{
	u32 mant = bits & 0x7fffff;
	int exp = (bits >> 23) & 0xff;
	u64 num;
	int e;

	if (neg)
		*neg = bits & 0x80000000u;
	if (exp == 0)
		return 0;			/* zero / subnormal ~= 0 */
	if (exp == 0xff)
		return U64_MAX;			/* inf / NaN */

	num = ((u64)1 << 23) | mant;		/* value = num * 2^(exp-127-23) */
	if (mul > 1) {
		if (num > U64_MAX / mul)
			return U64_MAX;
		num *= mul;
	}
	e = exp - 127 - 23 + (int)q;		/* fold the 2^q into the exponent */
	if (e >= 0) {
		if (e >= 64 || num > (U64_MAX >> e))
			return U64_MAX;
		return num << e;
	}
	e = -e;
	if (e >= 64)
		return 0;
	return (num + (1ULL << (e - 1))) >> e;	/* round-nearest */
}

static s32 usf_clamp_s32(u64 mag, bool neg)
{
	if (mag > S32_MAX)
		return neg ? S32_MIN : S32_MAX;
	return neg ? -(s32)mag : (s32)mag;
}

/* Quantise one sample axis to a raw scan value for its device's scale. */
static s32 usf_scale_sample(const struct usf_sensor *s, u32 val_bits)
{
	bool neg;
	u64 val_q;

	if (!s->res_q)		/* no resolution reported: micro-unit fallback */
		return usf_clamp_s32(usf_f32_scaled(val_bits, 1000000, 0, &neg),
				     neg);

	val_q = usf_f32_scaled(val_bits, 1, USF_SCALE_Q, &neg);
	if (val_q == U64_MAX)
		return neg ? S32_MIN : S32_MAX;
	return usf_clamp_s32((val_q + s->res_q / 2) / s->res_q, neg);
}

/*
 * Map a sample's AoC timestamp to CLOCK_BOOTTIME. The AoC stamps samples in ns
 * off the architected counter it shares with the AP, so aoc_ts_to_boottime_ns()
 * recovers the exact boottime; on the rare miss (firmware not ready, or a stamp
 * too far from now to trust) fall back to the current boottime. The first
 * mapping is logged once so the mapping can be checked on HW (a healthy sample
 * is a few ms old).
 */
static s64 usf_sample_boottime(struct usf_iio *usf, u64 aoc_ts)
{
	u64 boot = aoc_ts_to_boottime_ns(usf->aoc_dev, aoc_ts);

	if (!usf->ts_logged) {
		u64 now = ktime_get_boottime_ns();

		usf->ts_logged = true;
		dev_info(usf->dev,
			 "timestamp map: aoc_ts=%llu -> boottime=%llu (now=%llu, age=%lld ns)%s\n",
			 aoc_ts, boot, now, (s64)(now - boot),
			 boot ? "" : " [untrusted, substituting now]");
	}
	return (s64)(boot ? boot : ktime_get_boottime_ns());
}

/* Parse a type-9 compact sample batch and push each record to the IIO buffer. */
static void usf_handle_sample(struct usf_iio *usf, const u8 *pay, u32 plen)
{
	struct usf_sensor *match = NULL;
	struct iio_dev *indio;
	struct usf_sample_hdr hdr;
	u32 scount, dcount, sid, i, d;
	size_t stride, off;
	int k, n;
	/*
	 * The device scan is n data s32 at offsets 0.. then an 8-aligned s64
	 * timestamp. One 3-axis-sized buffer serves both scalar and vector
	 * devices: iio_push writes the timestamp using the device's scan_bytes,
	 * so for a scalar device it lands at offset 8 (over the unused axes).
	 */
	struct {
		s32 chan[3];
		aligned_s64 timestamp;
	} scan;

	if (plen < sizeof(hdr))
		return;
	memcpy(&hdr, pay, sizeof(hdr));
	sid = hdr.sampling_id;
	scount = usf_sample_count(&hdr);
	dcount = usf_sample_dcount(&hdr);
	stride = 8 + (size_t)dcount * 4;

	/*
	 * Hold sample_lock across the sampling_id lookup and the pushes:
	 * usf_buffer_predisable() clears buffer_on under the same lock, so once
	 * it returns no push can be in flight to race the IIO buffer teardown,
	 * even if the stream itself runs on for one-shot reads.
	 * iio_push_to_buffers is non-sleeping (kfifo), so this is safe under a
	 * spinlock.
	 */
	spin_lock(&usf->sample_lock);
	for (k = 0; k < usf->nsensors; k++) {
		if (usf->sensors[k]->sampling_id &&
		    usf->sensors[k]->sampling_id == sid) {
			match = usf->sensors[k];
			break;
		}
	}
	if (!match) {
		spin_unlock(&usf->sample_lock);
		return;			/* not one of our active streams */
	}
	indio = match->indio;
	n = min_t(int, match->ndata, dcount);
	if (!match->dcount_logged) {
		match->dcount_logged = true;
		dev_info(usf->dev, "%s: firmware sends %u value(s) per sample, %d mapped\n",
			 indio->name, dcount, match->ndata);
	}

	for (i = 0; i < scount; i++) {
		u64 tsp;
		s64 ts;

		off = 16 + (size_t)i * stride;
		if (off + stride > plen)
			break;
		tsp = get_unaligned_le64(pay + off);
		ts = usf_sample_boottime(usf, tsp & USF_SAMPLE_TS_MASK);

		memset(&scan, 0, sizeof(scan));
		for (d = 0; d < (u32)n; d++)
			scan.chan[d] = usf_scale_sample(match,
				get_unaligned_le32(pay + off + 8 + d * 4));

		if (match->is_distance)
			scan.chan[0] = USF_PROX_RANGE -
				       clamp(scan.chan[0], 0, USF_PROX_RANGE);

		memcpy(match->last, scan.chan, sizeof(match->last));
		WRITE_ONCE(match->have_last, true);

		if (match->buffer_on)
			iio_push_to_buffers_with_ts(indio, &scan, sizeof(scan),
						    ts);
	}
	spin_unlock(&usf->sample_lock);

	wake_up_interruptible(&match->sample_wq);
}

/*
 * AOCC rx callback. Runs in the per-service demux kthread; must not sleep.
 * Responses (type 2) matching the awaited txn wake the control path; async
 * samples (type 9) are demuxed to the IIO buffer by sampling_id.
 */
/* Sample batches from either channel (session rx thread; must not sleep). */
static void usf_iio_sample(void *ctx, const u8 *pay, u32 plen)
{
	usf_handle_sample(ctx, pay, plen);
}

/* CreateSampling: start the AoC stream for this sensor. */
static int usf_start_sampling(struct usf_sensor *s)
{
	struct usf_iio *usf = s->usf;
	s64 period_ns;
	u32 sid;
	int ret;

	period_ns = 1000000000LL / (s->samp_freq > 0 ? s->samp_freq : 50);
	s->client_id = 0xC0DE0000u | s->handle;

	ret = usf_session_start_sampling(usf->usf, s->handle, USF_IIO_MODE,
					 period_ns, s->client_id, &sid);
	if (ret)
		return ret;

	spin_lock(&usf->sample_lock);
	s->sampling_id = sid;
	spin_unlock(&usf->sample_lock);

	dev_dbg(usf->dev, "%s streaming: sampling_id=%u period=%lld ns\n",
		s->indio->name, sid, period_ns);
	return 0;
}

/* StopSampling: end the AoC stream for this sensor. */
static void usf_stop_sampling(struct usf_sensor *s)
{
	struct usf_iio *usf = s->usf;
	u32 sid;

	spin_lock(&usf->sample_lock);
	sid = s->sampling_id;
	s->sampling_id = 0;		/* stop accepting samples immediately */
	spin_unlock(&usf->sample_lock);

	usf_session_stop_sampling(usf->usf, s->handle, sid);
}

static bool usf_below_panel_running(struct usf_iio *usf)
{
	int i;

	guard(mutex)(&usf->stream_lock);

	for (i = 0; i < usf->nsensors; i++)
		if (usf->sensors[i]->below_panel && usf->sensors[i]->sampling_id)
			return true;

	return false;
}

/*
 * Not every firmware has to know this request, and one that hangs takes seconds
 * to fail, so do not ask all the time if it does not work.
 */
static void usf_tell_display(struct usf_iio *usf, bool on, u32 level, u32 glow)
{
	unsigned int delay_ms = USF_DISPLAY_RETRY_MS;
	int ret;

	ret = usf_session_set_display(usf->usf, level, USF_DISPLAY_SYNC_HZ,
				      on ? USF_DISPLAY_ON : USF_DISPLAY_OFF,
				      glow, READ_ONCE(usf->luma));
	if (!ret) {
		usf->told_on = on;
		usf->told_level = level;
		usf->told_glow = glow;
		if (usf->display_fails >= USF_DISPLAY_FAILS)
			dev_info(usf->dev, "the panel state gets through again\n");
		usf->display_fails = 0;
		return;
	}

	usf->display_fails++;
	if (usf->display_fails == USF_DISPLAY_FAILS)
		dev_warn(usf->dev, "cannot tell the panel state: %d\n", ret);
	if (usf->display_fails >= USF_DISPLAY_FAILS)
		delay_ms <<= min(usf->display_fails - USF_DISPLAY_FAILS + 1, 6);

	usf->display_retry = jiffies +
		msecs_to_jiffies(min(delay_ms, USF_DISPLAY_SLOW_MS));
}

/*
 * The firmware times the sensors below the panel by its sync signal. They give
 * no samples while the panel is on, unless the firmware knows about it.
 */
static void usf_display_work(struct work_struct *work)
{
	struct usf_iio *usf = container_of(to_delayed_work(work),
					   struct usf_iio, display_work);
	u32 level = 0, glow = 0;
	bool on, changed;

	if (!usf->enumerated || !usf->follower.panel)
		return;

	changed = atomic_xchg(&usf->panel_changed, 0);
	on = READ_ONCE(usf->panel_on);

	if (on)
		glow = READ_ONCE(usf->glow);
	if (on && usf->follower.panel->backlight)
		level = backlight_get_brightness(usf->follower.panel->backlight);

	if ((on != usf->told_on || level != usf->told_level ||
	     glow != usf->told_glow) &&
	    (changed || !usf->display_fails ||
	     time_after_eq(jiffies, usf->display_retry)))
		usf_tell_display(usf, on, level, glow);

	/* Nobody announces a new brightness, so look for it while it matters */
	if (on && usf_below_panel_running(usf))
		queue_delayed_work(system_freezable_wq, &usf->display_work,
				   msecs_to_jiffies(usf->display_fails ?
						    USF_DISPLAY_RETRY_MS :
						    USF_DISPLAY_MS));
}

static int usf_panel_enabled(struct drm_panel_follower *follower)
{
	struct usf_iio *usf = container_of(follower, struct usf_iio, follower);

	WRITE_ONCE(usf->panel_on, true);
	atomic_set(&usf->panel_changed, 1);
	mod_delayed_work(system_freezable_wq, &usf->display_work, 0);
	return 0;
}

static int usf_panel_disabling(struct drm_panel_follower *follower)
{
	struct usf_iio *usf = container_of(follower, struct usf_iio, follower);

	WRITE_ONCE(usf->panel_on, false);
	atomic_set(&usf->panel_changed, 1);
	mod_delayed_work(system_freezable_wq, &usf->display_work, 0);
	return 0;
}

static const struct drm_panel_follower_funcs usf_panel_follower_funcs = {
	.panel_enabled = usf_panel_enabled,
	.panel_disabling = usf_panel_disabling,
};

/* Start or stop the AoC stream to match who wants it. */
static int usf_update_stream(struct usf_sensor *s)
{
	bool want = (s->buffer_on || s->raw_on) && !s->sleep_paused;

	lockdep_assert_held(&s->usf->stream_lock);

	if (want && !s->sampling_id) {
		int ret;

		if (s->below_panel)
			mod_delayed_work(system_freezable_wq,
					 &s->usf->display_work, 0);
		ret = usf_start_sampling(s);
		if (ret)
			return ret;
	} else if (!want && s->sampling_id) {
		usf_stop_sampling(s);
	} else {
		return 0;
	}

	/* Whoever works out the light of the panel waits for this with poll() */
	if (s->below_panel)
		sysfs_notify(&s->usf->dev->kobj, NULL, "panel_glow");

	return 0;
}

static int usf_set_buffer_on(struct usf_sensor *s, bool on)
{
	struct usf_iio *usf = s->usf;
	int ret;

	mutex_lock(&usf->stream_lock);
	spin_lock(&usf->sample_lock);
	s->buffer_on = on;
	spin_unlock(&usf->sample_lock);

	ret = usf_update_stream(s);
	if (ret) {
		spin_lock(&usf->sample_lock);
		s->buffer_on = false;
		spin_unlock(&usf->sample_lock);
	}
	mutex_unlock(&usf->stream_lock);

	return ret;
}

static int usf_buffer_postenable(struct iio_dev *indio_dev)
{
	return usf_set_buffer_on(iio_priv(indio_dev), true);
}

static int usf_buffer_predisable(struct iio_dev *indio_dev)
{
	return usf_set_buffer_on(iio_priv(indio_dev), false);
}

static const struct iio_buffer_setup_ops usf_buffer_ops = {
	.postenable = usf_buffer_postenable,
	.predisable = usf_buffer_predisable,
};

/*
 * Derive the IIO scale from the sensor's reported resolution (id9). raw =
 * round(value / resolution) [res_q = resolution << USF_SCALE_Q] and SCALE =
 * resolution * unit factor. If the firmware gives no usable resolution, fall
 * back to fixed micro-units (SCALE = 1e-6 * unit factor), matching the original
 * behaviour for that sensor.
 */
static void usf_set_scale(struct usf_sensor *s, const struct usf_type_map *map,
			  u32 res_bits)
{
	u64 res_q = usf_f32_scaled(res_bits, 1, USF_SCALE_Q, NULL);
	u64 scale = usf_f32_scaled(res_bits, map->unit_nano, 0, NULL);

	if (res_q && res_q != U64_MAX && scale && scale != U64_MAX) {
		s->res_q = res_q;
		s->scale_nano = scale;
	} else {
		s->res_q = 0;			/* micro-unit fallback */
		s->scale_nano = map->unit_nano / 1000000;
	}
}

static int usf_register_sensor(struct usf_iio *usf, u32 handle,
			       const char *name,
			       const struct usf_type_map *map, u32 res_bits)
{
	struct iio_dev *indio;
	struct usf_sensor *s;
	int ret;

	if (usf->nsensors >= USF_MAX_DEV)
		return -ENOSPC;

	indio = devm_iio_device_alloc(usf->dev, sizeof(*s));
	if (!indio)
		return -ENOMEM;
	s = iio_priv(indio);
	s->usf = usf;
	s->indio = indio;
	strscpy(s->usf_name, name);
	s->handle = handle;
	s->ndata = map->ndata;
	s->is_distance = map->channels == usf_prox_channels;
	s->below_panel = map->below_panel && usf->follower.panel;
	init_waitqueue_head(&s->sample_wq);
	s->samp_freq = rate > 0 ? rate : 50;
	usf_set_scale(s, map, res_bits);

	indio->name = map->iio_name;
	indio->label = map->label;
	indio->info = &usf_iio_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = map->channels;
	indio->num_channels = map->num_channels;
	indio->available_scan_masks = map->scan_masks;

	/* Ahead of the registration, so it is cancelled after the last read. */
	ret = devm_delayed_work_autocancel(usf->dev, &s->raw_idle_work,
					   usf_raw_idle_work);
	if (ret)
		return ret;

	ret = devm_iio_kfifo_buffer_setup(usf->dev, indio, &usf_buffer_ops);
	if (ret)
		return ret;

	ret = devm_iio_device_register(usf->dev, indio);
	if (ret)
		return ret;

	/* The other sensors may run already */
	mutex_lock(&usf->stream_lock);
	spin_lock(&usf->sample_lock);
	usf->sensors[usf->nsensors++] = s;
	spin_unlock(&usf->sample_lock);
	mutex_unlock(&usf->stream_lock);

	dev_info(usf->dev,
		 "registered %s for USF '%s' (handle 0x%x) scale=%llu.%09llu%s\n",
		 map->iio_name, name, handle, s->scale_nano / USF_NANO,
		 s->scale_nano % USF_NANO, s->res_q ? "" : " (micro fallback)");
	return 0;
}

static bool usf_seen(struct usf_iio *usf, u32 handle)
{
	int i;

	for (i = 0; i < usf->nseen; i++)
		if (usf->seen[i] == handle)
			return true;

	return usf->nseen >= USF_LIST_MAX;
}

/*
 * Enumerate the AoC sensors and register an IIO device for each supported one
 * (optionally filtered by the sensor= module param). Skips those that an
 * earlier call has seen.
 */
static void usf_enumerate(struct usf_iio *usf)
{
	u32 handles[USF_LIST_MAX];
	char name[USF_NAME_MAX];
	bool filtered = sensor && sensor[0];
	int count, i, m;
	u32 res_bits;

	count = usf_session_sensor_list(usf->usf, handles, USF_LIST_MAX);
	if (count <= 0) {
		dev_warn(usf->dev, "GetSensorList returned %d\n", count);
		return;
	}
	usf->info_failed = false;
	if (!usf->nseen)
		dev_info(usf->dev, "enumerated %d USF sensors\n", count);

	for (i = 0; i < count; i++) {
		if (usf_seen(usf, handles[i]))
			continue;
		if (usf_session_sensor_info(usf->usf, handles[i], name,
					    sizeof(name), &res_bits)) {
			usf->info_failed = true;
			continue;
		}
		usf->seen[usf->nseen++] = handles[i];
		dev_info(usf->dev, "  handle 0x%02x : %s\n", handles[i], name);

		if (filtered && !usf_name_has(name, sensor))
			continue;
		/* The same sensor without the filter, twice as "usf_als" */
		if (usf->follower.panel && usf_name_has(name, "Ambient Light Raw"))
			continue;
		for (m = 0; m < (int)ARRAY_SIZE(usf_type_maps); m++) {
			if (usf_name_has(name, usf_type_maps[m].match)) {
				usf->found |= BIT(m);
				if (usf_type_maps[m].needs_panel &&
				    !usf->follower.panel)
					break;
				usf_register_sensor(usf, handles[i], name,
						    &usf_type_maps[m], res_bits);
				break;
			}
		}
	}
	if (!usf->nsensors && !usf->late_tries)
		dev_warn(usf->dev, "no registerable sensors%s%s\n",
			 filtered ? " matching " : "", filtered ? sensor : "");
}

static void usf_pause(struct usf_iio *usf, bool pause)
{
	int i, ret;

	for (i = 0; i < usf->nsensors; i++) {
		struct usf_sensor *s = usf->sensors[i];

		mutex_lock(&usf->stream_lock);
		s->sleep_paused = pause;
		ret = usf_update_stream(s);
		mutex_unlock(&usf->stream_lock);
		if (ret)
			dev_warn(usf->dev, "%s: cannot restart streaming: %d\n",
				 s->indio->name, ret);
	}
}

/* The firmware may hand out other handles after it has started again */
static int usf_find_sensors(struct usf_iio *usf)
{
	u32 handles[USF_LIST_MAX];
	char name[USF_NAME_MAX];
	int count, found = 0, i, j;

	count = usf_session_sensor_list(usf->usf, handles, USF_LIST_MAX);
	if (count < 0)
		return count;

	usf->nseen = 0;
	for (i = 0; i < count; i++) {
		if (usf_session_sensor_info(usf->usf, handles[i], name,
					    sizeof(name), NULL))
			continue;

		for (j = 0; j < usf->nsensors; j++) {
			if (strcmp(usf->sensors[j]->usf_name, name))
				continue;

			usf->sensors[j]->handle = handles[i];
			usf->seen[usf->nseen++] = handles[i];
			found++;
			break;
		}
	}

	return found < usf->nsensors ? -EAGAIN : 0;
}

/* Reschedule the bootstrap if we have retries left; otherwise give up. */
static bool usf_retry(struct usf_iio *usf, const char *why)
{
	unsigned int delay_ms;

	if (usf->retries++ >= USF_MAX_RETRIES) {
		dev_warn(usf->dev, "giving up after %u retries: %s\n",
			 usf->retries, why);
		return false;
	}

	delay_ms = usf->retries < USF_FAST_RETRIES ? USF_RETRY_MS
						   : USF_RETRY_SLOW_MS;
	if (usf->retries == USF_FAST_RETRIES)
		dev_info(usf->dev,
			 "%s; still waiting, slowing to %u s between tries\n",
			 why, USF_RETRY_SLOW_MS / 1000);
	else
		dev_dbg(usf->dev, "%s; retry %u/%u\n", why, usf->retries,
			USF_MAX_RETRIES);

	schedule_delayed_work(&usf->enum_work, msecs_to_jiffies(delay_ms));

	return true;
}

/* Until all are there that only boards with a panel in the DT get. */
static void usf_look_again(struct usf_iio *usf)
{
	bool missing = usf->info_failed;
	int m;

	for (m = 0; m < (int)ARRAY_SIZE(usf_type_maps); m++)
		if (usf_type_maps[m].needs_panel && !(usf->found & BIT(m)))
			missing = true;

	if (missing && usf->late_tries++ < USF_LATE_TRIES)
		queue_delayed_work(system_freezable_wq, &usf->enum_work,
				   msecs_to_jiffies(USF_LATE_MS));
}

static void usf_iio_enumerate_work(struct work_struct *work)
{
	struct usf_iio *usf = container_of(to_delayed_work(work),
					   struct usf_iio, enum_work);
	int ret;

	if (usf->enumerated) {
		usf_enumerate(usf);
		usf_look_again(usf);
		return;
	}

	ret = usf_session_open(usf->usf);
	if (ret) {
		/* AoC / AOCC not up yet: transient, keep retrying. */
		usf_retry(usf, "AOCC channels not ready");
		return;
	}

	/*
	 * The servers stay dormant until the registry is up, so load it before
	 * bootstrapping rather than waiting for something else to do it.  The
	 * loader is a no-op once the registry is in, so a retry here, or the
	 * wake-gesture driver having got there first, costs nothing.
	 */
	ret = usf_registry_load(usf->usf);
	if (ret) {
		usf_session_close(usf->usf);
		usf_retry(usf, "sensor registry not loaded");
		return;
	}

	ret = usf_session_bootstrap(usf->usf);
	if (ret) {
		/* -EAGAIN: the servers did not come up after the registry. */
		usf_session_close(usf->usf);
		usf_retry(usf, "USF servers not responding after registry load");
		return;
	}

	if (usf->nsensors) {
		ret = usf_find_sensors(usf);
		if (ret && usf_retry(usf, "not all sensors are back"))
			return;
	}

	usf->enumerated = true;

	if (usf->nsensors)
		usf_pause(usf, false);
	else
		usf_enumerate(usf);
	if (usf->follower.panel) {
		mod_delayed_work(system_freezable_wq, &usf->display_work, 0);
		usf_look_again(usf);
	}
}

static ssize_t enumerate_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct usf_iio *usf = dev_get_drvdata(dev);
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	if (val && !usf->enumerated) {
		usf->retries = 0;
		schedule_delayed_work(&usf->enum_work, 0);
	}
	return count;
}
static DEVICE_ATTR_WO(enumerate);

/*
 * How much light the panel sends into the light sensor below it, and how bright
 * the picture above the sensor is, both in thousandths. It depends on what is
 * shown, so someone who can see the picture has to work it out. Reads as 1 while
 * a sensor needs it.
 */
static ssize_t panel_glow_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct usf_iio *usf = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", usf_below_panel_running(usf));
}

static ssize_t panel_glow_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct usf_iio *usf = dev_get_drvdata(dev);
	u32 glow, luma;

	if (sscanf(buf, "%u %u", &glow, &luma) != 2)
		return -EINVAL;

	WRITE_ONCE(usf->luma, luma);
	WRITE_ONCE(usf->glow, glow);
	mod_delayed_work(system_freezable_wq, &usf->display_work, 0);
	return count;
}
static DEVICE_ATTR_RW(panel_glow);

static struct attribute *usf_iio_attrs[] = {
	&dev_attr_enumerate.attr,
	&dev_attr_panel_glow.attr,
	NULL,
};

static umode_t usf_iio_attr_visible(struct kobject *kobj,
				    struct attribute *attr, int n)
{
	if (attr == &dev_attr_panel_glow.attr &&
	    !drm_is_panel_follower(kobj_to_dev(kobj)))
		return 0;

	return attr->mode;
}

static const struct attribute_group usf_iio_group = {
	.attrs = usf_iio_attrs,
	.is_visible = usf_iio_attr_visible,
};
__ATTRIBUTE_GROUPS(usf_iio);

/*
 * The AOC carries the USF services and the clock domain the samples are
 * stamped in, so the bridge needs its device, not just its services.
 */
static struct device *usf_iio_get_aoc(struct device *dev)
{
	struct platform_device *aoc_pdev;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "google,aoc", 0);
	if (!np) {
		dev_err(dev, "no google,aoc phandle\n");
		return ERR_PTR(-EINVAL);
	}

	aoc_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!aoc_pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (!aoc_is_ready(&aoc_pdev->dev)) {
		put_device(&aoc_pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return &aoc_pdev->dev;
}

static int usf_iio_probe(struct platform_device *pdev)
{
	struct usf_iio *usf;
	int ret;

	usf = devm_kzalloc(&pdev->dev, sizeof(*usf), GFP_KERNEL);
	if (!usf)
		return -ENOMEM;

	usf->dev = &pdev->dev;

	usf->aoc_dev = usf_iio_get_aoc(&pdev->dev);
	if (IS_ERR(usf->aoc_dev))
		return PTR_ERR(usf->aoc_dev);

	usf->usf = usf_session_alloc(&pdev->dev, usf->aoc_dev, usf_iio_sample,
				     usf);
	if (IS_ERR(usf->usf)) {
		put_device(usf->aoc_dev);
		return PTR_ERR(usf->usf);
	}

	mutex_init(&usf->stream_lock);
	spin_lock_init(&usf->sample_lock);
	INIT_DELAYED_WORK(&usf->enum_work, usf_iio_enumerate_work);
	INIT_DELAYED_WORK(&usf->display_work, usf_display_work);
	platform_set_drvdata(pdev, usf);

	/* Only boards with sensors below the panel name it */
	if (drm_is_panel_follower(&pdev->dev)) {
		usf->follower.funcs = &usf_panel_follower_funcs;
		ret = drm_panel_add_follower(&pdev->dev, &usf->follower);
		if (ret) {
			put_device(usf->aoc_dev);
			return dev_err_probe(&pdev->dev, ret,
					     "cannot follow the panel\n");
		}
	}

	if (autopoll)
		schedule_delayed_work(&usf->enum_work, 0);

	return 0;
}

static void usf_iio_remove(struct platform_device *pdev)
{
	struct usf_iio *usf = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&usf->enum_work);
	if (usf->follower.panel)
		drm_panel_remove_follower(&usf->follower);
	/* The IIO devices go away later and can still ask for it */
	disable_delayed_work_sync(&usf->display_work);
	usf_session_close(usf->usf);
	put_device(usf->aoc_dev);
}

static const struct of_device_id usf_iio_of_match[] = {
	{ .compatible = "google,aoc-usf" },
	{ }
};
MODULE_DEVICE_TABLE(of, usf_iio_of_match);

/*
 * Pause every live stream across system sleep.  Each sample is an AoC mailbox
 * message, and an AoC mailbox interrupt wakes the SoC from suspend-to-RAM, so
 * an accelerometer left streaming at 100 Hz (iio-sensor-proxy does, for screen
 * rotation) brought komodo straight back out of every deep sleep, about half a
 * second in.  Downstream gets the same effect from the Android sensor service
 * stopping non-wakeup sensors when the screen goes off; nothing does that
 * here, so do it at suspend and restart the same streams on resume.  The IIO
 * buffers stay enabled throughout: their readers just see a gap.
 */
static int usf_iio_suspend(struct device *dev)
{
	usf_pause(dev_get_drvdata(dev), true);

	return 0;
}

static int usf_iio_resume(struct device *dev)
{
	usf_pause(dev_get_drvdata(dev), false);

	return 0;
}

static int usf_iio_freeze(struct device *dev)
{
	struct usf_iio *usf = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&usf->enum_work);
	usf_pause(usf, true);
	usf_session_close(usf->usf);

	return 0;
}

/* The firmware can have started again, and wants its registry first */
static int usf_iio_restore(struct device *dev)
{
	struct usf_iio *usf = dev_get_drvdata(dev);

	if (!usf->enumerated && !autopoll)
		return 0;

	usf->enumerated = false;
	usf->retries = 0;
	usf->told_on = false;
	usf->told_level = 0;
	usf->told_glow = 0;
	schedule_delayed_work(&usf->enum_work, 0);

	return 0;
}

static const struct dev_pm_ops usf_iio_pm_ops = {
	.suspend = pm_sleep_ptr(usf_iio_suspend),
	.resume = pm_sleep_ptr(usf_iio_resume),
	.freeze = pm_sleep_ptr(usf_iio_freeze),
	.thaw = pm_sleep_ptr(usf_iio_restore),
	.poweroff = pm_sleep_ptr(usf_iio_freeze),
	.restore = pm_sleep_ptr(usf_iio_restore),
};

static struct platform_driver usf_iio_driver = {
	.driver = {
		.name = "aoc-usf-iio",
		.of_match_table = usf_iio_of_match,
		.dev_groups = usf_iio_groups,
		.pm = pm_ptr(&usf_iio_pm_ops),
	},
	.probe = usf_iio_probe,
	.remove = usf_iio_remove,
};

module_platform_driver(usf_iio_driver);

MODULE_DESCRIPTION("AoC USF sensor framework to IIO bridge");
MODULE_LICENSE("GPL");
