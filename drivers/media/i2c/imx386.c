// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX386 image sensor, as fitted in the Pixel 8 (rear ultrawide).
 *
 * RAW10 over 4 D-PHY lanes: the full array, 4032x3016, at 30 fps, and
 * 4032x2272, cropped to 16:9, and both of them binned 2x2, 2016x1508 and
 * 2016x1136, at up to 60 fps. The register tables are the ones of the vendor.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX386_REG_ID		CCI_REG16(0x0016)
#define IMX386_ID		0x0386
#define IMX386_REG_MODE_SELECT	CCI_REG8(0x0100)
#define IMX386_REG_ORIENTATION	CCI_REG8(0x0101)	/* bit 0: h mirror, bit 1: v flip */
#define IMX386_REG_EXPOSURE	CCI_REG16(0x0202)
#define IMX386_REG_AGAIN	CCI_REG16(0x0204)
#define IMX386_REG_FLL		CCI_REG16(0x0340)
#define IMX386_REG_TEST_PATTERN	CCI_REG16(0x0600)

/* The full array, in whose pixels a selection is given */
#define IMX386_WIDTH		4032
#define IMX386_HEIGHT		3016
#define IMX386_LLP		4296	/* in every mode */
#define IMX386_FLL_MAX		0xffff
#define IMX386_DEFAULT_FPS	30
#define IMX386_EXPOSURE_MIN	1
#define IMX386_EXPOSURE_STEP	1
#define IMX386_EXPOSURE_MARGIN	20
#define IMX386_DEFAULT_EXPOSURE	2000
#define IMX386_AGAIN_MIN	0	/* gain = 512 / (512 - code) */
#define IMX386_AGAIN_MAX	480

/* The tables only fit this clock */
#define IMX386_MCLK_RATE	24576000
#define IMX386_NUM_LANES	4

/* Two bits per cycle on each lane */
enum { IMX386_LINK_1548, IMX386_LINK_1538 };

static const s64 imx386_link_freq[] = {
	/* 24.576 MHz / 12 * 756 = 1548.288 Mbps */
	[IMX386_LINK_1548] = 774144000,
	/* 24.576 MHz / 14 * 876 = 1537.755 Mbps, rounded down */
	[IMX386_LINK_1538] = 768877714,
};

/*
 * In the order they are turned on, with the delay after each step. The main
 * camera of the Pixel 8 shares the I/O supply and has to be on before it.
 */
static const struct {
	const char *name;
	unsigned int on_us, off_us;
} imx386_supplies[] = {
	{ "main-vana", 500 },
	{ "main-vdig", 750, 500 },
	{ "vddio", 0, 500 },
	{ "vdig" },
	{ "vaf" },
	{ "vana", 100 },
};

static const struct cci_reg_sequence imx386_init[] = {
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x93 },
	{ CCI_REG8(0x3a7d), 0x00 },
	{ CCI_REG8(0x3a7e), 0x03 },
	{ CCI_REG8(0x3a7f), 0x05 },
	{ CCI_REG8(0x3100), 0x00 },
	{ CCI_REG8(0x3101), 0x40 },
	{ CCI_REG8(0x3102), 0x00 },
	{ CCI_REG8(0x3103), 0x10 },
	{ CCI_REG8(0x3104), 0x01 },
	{ CCI_REG8(0x3105), 0xe8 },
	{ CCI_REG8(0x3106), 0x01 },
	{ CCI_REG8(0x3107), 0xf0 },
	{ CCI_REG8(0x3150), 0x04 },
	{ CCI_REG8(0x3151), 0x03 },
	{ CCI_REG8(0x3152), 0x02 },
	{ CCI_REG8(0x3153), 0x01 },
	{ CCI_REG8(0x5a86), 0x00 },
	{ CCI_REG8(0x5a87), 0x82 },
	{ CCI_REG8(0x5d1a), 0x00 },
	{ CCI_REG8(0x5d95), 0x02 },
	{ CCI_REG8(0x5e1b), 0x00 },
	{ CCI_REG8(0x5f5a), 0x00 },
	{ CCI_REG8(0x5f5b), 0x04 },
	{ CCI_REG8(0x682c), 0x31 },
	{ CCI_REG8(0x6831), 0x31 },
	{ CCI_REG8(0x6835), 0x0e },
	{ CCI_REG8(0x6836), 0x31 },
	{ CCI_REG8(0x6838), 0x30 },
	{ CCI_REG8(0x683a), 0x06 },
	{ CCI_REG8(0x683b), 0x33 },
	{ CCI_REG8(0x683d), 0x30 },
	{ CCI_REG8(0x6842), 0x31 },
	{ CCI_REG8(0x6844), 0x31 },
	{ CCI_REG8(0x6847), 0x31 },
	{ CCI_REG8(0x6849), 0x31 },
	{ CCI_REG8(0x684d), 0x0e },
	{ CCI_REG8(0x684e), 0x32 },
	{ CCI_REG8(0x6850), 0x31 },
	{ CCI_REG8(0x6852), 0x06 },
	{ CCI_REG8(0x6853), 0x33 },
	{ CCI_REG8(0x6855), 0x31 },
	{ CCI_REG8(0x685a), 0x32 },
	{ CCI_REG8(0x685c), 0x33 },
	{ CCI_REG8(0x685f), 0x31 },
	{ CCI_REG8(0x6861), 0x33 },
	{ CCI_REG8(0x6865), 0x0d },
	{ CCI_REG8(0x6866), 0x33 },
	{ CCI_REG8(0x6868), 0x31 },
	{ CCI_REG8(0x686b), 0x34 },
	{ CCI_REG8(0x686d), 0x31 },
	{ CCI_REG8(0x6872), 0x32 },
	{ CCI_REG8(0x6877), 0x33 },
	{ CCI_REG8(0x7ff0), 0x01 },
	{ CCI_REG8(0x7ff4), 0x08 },
	{ CCI_REG8(0x7ff5), 0x3c },
	{ CCI_REG8(0x7ffa), 0x01 },
	{ CCI_REG8(0x7ffd), 0x00 },
	{ CCI_REG8(0x831e), 0x00 },
	{ CCI_REG8(0x831f), 0x00 },
	{ CCI_REG8(0x9301), 0xbd },
	{ CCI_REG8(0x9b94), 0x03 },
	{ CCI_REG8(0x9b95), 0x00 },
	{ CCI_REG8(0x9b96), 0x08 },
	{ CCI_REG8(0x9b97), 0x00 },
	{ CCI_REG8(0x9b98), 0x0a },
	{ CCI_REG8(0x9b99), 0x00 },
	{ CCI_REG8(0x9ba7), 0x18 },
	{ CCI_REG8(0x9ba8), 0x18 },
	{ CCI_REG8(0x9d04), 0x08 },
	{ CCI_REG8(0x9d50), 0x8c },
	{ CCI_REG8(0x9d51), 0x64 },
	{ CCI_REG8(0x9d52), 0x50 },
	{ CCI_REG8(0x9e31), 0x04 },
	{ CCI_REG8(0x9e32), 0x04 },
	{ CCI_REG8(0x9e33), 0x04 },
	{ CCI_REG8(0x9e34), 0x04 },
	{ CCI_REG8(0xa200), 0x00 },
	{ CCI_REG8(0xa201), 0x0a },
	{ CCI_REG8(0xa202), 0x00 },
	{ CCI_REG8(0xa203), 0x0a },
	{ CCI_REG8(0xa204), 0x00 },
	{ CCI_REG8(0xa205), 0x0a },
	{ CCI_REG8(0xa206), 0x01 },
	{ CCI_REG8(0xa207), 0xc0 },
	{ CCI_REG8(0xa208), 0x00 },
	{ CCI_REG8(0xa209), 0xc0 },
	{ CCI_REG8(0xa20c), 0x00 },
	{ CCI_REG8(0xa20d), 0x0a },
	{ CCI_REG8(0xa20e), 0x00 },
	{ CCI_REG8(0xa20f), 0x0a },
	{ CCI_REG8(0xa210), 0x00 },
	{ CCI_REG8(0xa211), 0x0a },
	{ CCI_REG8(0xa212), 0x01 },
	{ CCI_REG8(0xa213), 0xc0 },
	{ CCI_REG8(0xa214), 0x00 },
	{ CCI_REG8(0xa215), 0xc0 },
	{ CCI_REG8(0xa300), 0x00 },
	{ CCI_REG8(0xa301), 0x0a },
	{ CCI_REG8(0xa302), 0x00 },
	{ CCI_REG8(0xa303), 0x0a },
	{ CCI_REG8(0xa304), 0x00 },
	{ CCI_REG8(0xa305), 0x0a },
	{ CCI_REG8(0xa306), 0x01 },
	{ CCI_REG8(0xa307), 0xc0 },
	{ CCI_REG8(0xa308), 0x00 },
	{ CCI_REG8(0xa309), 0xc0 },
	{ CCI_REG8(0xa30c), 0x00 },
	{ CCI_REG8(0xa30d), 0x0a },
	{ CCI_REG8(0xa30e), 0x00 },
	{ CCI_REG8(0xa30f), 0x0a },
	{ CCI_REG8(0xa310), 0x00 },
	{ CCI_REG8(0xa311), 0x0a },
	{ CCI_REG8(0xa312), 0x01 },
	{ CCI_REG8(0xa313), 0xc0 },
	{ CCI_REG8(0xa314), 0x00 },
	{ CCI_REG8(0xa315), 0xc0 },
	{ CCI_REG8(0xbc19), 0x01 },
	{ CCI_REG8(0xbc1c), 0x0a },
	{ CCI_REG8(0x4041), 0x00 },
	{ CCI_REG8(0x300b), 0x01 },
	{ CCI_REG8(0x5adc), 0x00 },
	{ CCI_REG8(0x5add), 0x2c },
	{ CCI_REG8(0x5ade), 0x00 },
	{ CCI_REG8(0x5adf), 0x06 },
	{ CCI_REG8(0x4669), 0xff },
	{ CCI_REG8(0x466a), 0xfe },
	{ CCI_REG8(0x465e), 0x00 },
	{ CCI_REG8(0x4670), 0x00 },
	{ CCI_REG8(0x46d0), 0x09 },
	{ CCI_REG8(0x5c0c), 0x01 },
	{ CCI_REG8(0x5c0d), 0x00 },
	{ CCI_REG8(0x5ade), 0x00 },
	{ CCI_REG8(0x5adf), 0x06 },
	{ CCI_REG8(0x4669), 0xff },
	{ CCI_REG8(0x5c0c), 0x01 },
	{ CCI_REG8(0x5a5f), 0x00 },
	{ CCI_REG8(0x30a0), 0x01 },
	{ CCI_REG8(0x30a1), 0x00 },
};

/*
 * Every mode table writes the same registers, so that nothing of the mode
 * before is left.
 */
static const struct cci_reg_sequence imx386_4032x3016_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xc3 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x1a },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x00 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xc8 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x02 },
	{ CCI_REG8(0x30e7), 0x59 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x02 },
	{ CCI_REG8(0x9311), 0x00 },
	{ CCI_REG8(0xa0cd), 0x19 },
	{ CCI_REG8(0xa0ce), 0x19 },
	{ CCI_REG8(0xa0cf), 0x19 },
	{ CCI_REG8(0x0202), 0x0c },
	{ CCI_REG8(0x0203), 0x06 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

static const struct cci_reg_sequence imx386_4032x2272_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xc3 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0e },
	{ CCI_REG8(0x030e), 0x03 },
	{ CCI_REG8(0x030f), 0x6c },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0x14 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x74 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x53 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xc0 },
	{ CCI_REG8(0x040e), 0x08 },
	{ CCI_REG8(0x040f), 0xe0 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x08 },
	{ CCI_REG8(0x034f), 0xe0 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x02 },
	{ CCI_REG8(0x9311), 0x00 },
	{ CCI_REG8(0xa0cd), 0x19 },
	{ CCI_REG8(0xa0ce), 0x19 },
	{ CCI_REG8(0xa0cf), 0x19 },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

static const struct cci_reg_sequence imx386_2016x1508_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x97 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0x07 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0b },
	{ CCI_REG8(0x034b), 0xc7 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xe0 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0xe4 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0xe4 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x01 },
	{ CCI_REG8(0x9311), 0x3f },
	{ CCI_REG8(0xa0cd), 0x0a },
	{ CCI_REG8(0xa0ce), 0x0a },
	{ CCI_REG8(0xa0cf), 0x0a },
	{ CCI_REG8(0x0202), 0x06 },
	{ CCI_REG8(0x0203), 0xf3 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

static const struct cci_reg_sequence imx386_2016x1136_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x6b },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0xf4 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x10 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0xf9 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0x74 },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0xbf },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x53 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0xe0 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x70 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0xe0 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x70 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x00 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x01 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x01 },
	{ CCI_REG8(0x9311), 0x3f },
	{ CCI_REG8(0xa0cd), 0x0a },
	{ CCI_REG8(0xa0ce), 0x0a },
	{ CCI_REG8(0xa0cf), 0x0a },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0xe5 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

struct imx386_mode {
	unsigned int width, height;
	unsigned int fll_min;
	u32 pixel_rate;
	unsigned int link_freq;	/* index in imx386_link_freq */
	struct v4l2_rect crop;	/* in the full array */
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

/* The first one is the default */
static const struct imx386_mode imx386_modes[] = {
	{
		.width = 4032, .height = 3016,
		.fll_min = 3098,	/* 30 fps */
		/* 24.576 MHz / 4 * 195 / (6 * 2) * 4 */
		.pixel_rate = 399360000,
		.link_freq = IMX386_LINK_1548,
		.crop = { 0, 0, 4032, 3016 },
		.regs = imx386_4032x3016_regs,
		.num_regs = ARRAY_SIZE(imx386_4032x3016_regs),
	}, {
		.width = 4032, .height = 2272,
		.fll_min = 2324,	/* 60 fps */
		/* 24.576 MHz / 4 * 195 / (4 * 2) * 4 */
		.pixel_rate = 599040000,
		.link_freq = IMX386_LINK_1538,
		.crop = { 0, 372, 4032, 2272 },
		.regs = imx386_4032x2272_regs,
		.num_regs = ARRAY_SIZE(imx386_4032x2272_regs),
	}, {
		.width = 2016, .height = 1508,
		.fll_min = 1799,	/* 60 fps */
		/* 24.576 MHz / 4 * 151 / (4 * 2) * 4 */
		.pixel_rate = 463872000,
		.link_freq = IMX386_LINK_1548,
		.crop = { 0, 0, 4032, 3016 },
		.regs = imx386_2016x1508_regs,
		.num_regs = ARRAY_SIZE(imx386_2016x1508_regs),
	}, {
		.width = 2016, .height = 1136,
		.fll_min = 1273,	/* 60 fps */
		/* 24.576 MHz / 4 * 107 / (4 * 2) * 4 */
		.pixel_rate = 328704000,
		.link_freq = IMX386_LINK_1548,
		.crop = { 0, 372, 4032, 2272 },
		.regs = imx386_2016x1136_regs,
		.num_regs = ARRAY_SIZE(imx386_2016x1136_regs),
	},
};

struct imx386 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct regulator *supplies[ARRAY_SIZE(imx386_supplies)];
	struct gpio_desc *reset;
	struct clk *mclk;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate, *link_freq, *hblank, *vblank, *exposure;
	struct v4l2_ctrl *hflip, *vflip;
	const struct imx386_mode *mode;		/* of the active format */
	const struct imx386_mode *loaded;	/* in the sensor since it was powered up */
};

/* Readout order by flip: index = vflip << 1 | hflip */
static const u32 imx386_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx386_test_patterns[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Grey Color Bars",
	"PN9",
};

static inline struct imx386 *to_imx386(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx386, sd);
}

static unsigned int imx386_orientation(const struct imx386 *imx)
{
	return imx->hflip->val | imx->vflip->val << 1;
}

/* The Bayer order with the flips asked for */
static u32 imx386_code(const struct imx386 *imx)
{
	return imx386_codes[imx386_orientation(imx)];
}

/* The longest exposure follows the frame length */
static int imx386_set_exposure_range(struct imx386 *imx, unsigned int vblank)
{
	int max = imx->mode->height + vblank - IMX386_EXPOSURE_MARGIN;

	return __v4l2_ctrl_modify_range(imx->exposure, IMX386_EXPOSURE_MIN, max,
					IMX386_EXPOSURE_STEP,
					min(IMX386_DEFAULT_EXPOSURE, max));
}

static int imx386_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx386 *imx = container_of(ctrl->handler, struct imx386, ctrls);
	struct device *dev = imx->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_HFLIP || ctrl->id == V4L2_CID_VFLIP) {
		struct v4l2_subdev_state *state = v4l2_subdev_get_locked_active_state(&imx->sd);

		v4l2_subdev_state_get_format(state, 0)->code = imx386_code(imx);
	}
	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = imx386_set_exposure_range(imx, ctrl->val);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(imx->regmap, IMX386_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx->regmap, IMX386_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx->regmap, IMX386_REG_FLL, imx->mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(imx->regmap, IMX386_REG_ORIENTATION, imx386_orientation(imx), &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(imx->regmap, IMX386_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	}
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx386_ctrl_ops = { .s_ctrl = imx386_set_ctrl };

/* The blanking for IMX386_DEFAULT_FPS, which every mode can do */
static unsigned int imx386_default_vblank(const struct imx386_mode *mode)
{
	return mode->pixel_rate / (IMX386_LLP * IMX386_DEFAULT_FPS) - mode->height;
}

static int imx386_init_controls(struct imx386 *imx)
{
	const struct imx386_mode *mode = imx->mode;
	unsigned int hblank = IMX386_LLP - mode->width;
	unsigned int vblank = imx386_default_vblank(mode);
	struct v4l2_ctrl_handler *h = &imx->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	/* How the module is mounted, for userspace to turn the image upright */
	ret = v4l2_fwnode_device_parse(imx->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(h, 11);
	imx->pixel_rate = v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE, mode->pixel_rate,
					    mode->pixel_rate, 1, mode->pixel_rate);
	if (imx->pixel_rate)
		imx->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	imx->link_freq = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(imx386_link_freq) - 1,
						mode->link_freq, imx386_link_freq);
	if (imx->link_freq)
		imx->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	imx->hblank = v4l2_ctrl_new_std(h, NULL, V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (imx->hblank)
		imx->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	imx->vblank = v4l2_ctrl_new_std(h, &imx386_ctrl_ops, V4L2_CID_VBLANK,
					mode->fll_min - mode->height,
					IMX386_FLL_MAX - mode->height, 1, vblank);
	imx->exposure = v4l2_ctrl_new_std(h, &imx386_ctrl_ops, V4L2_CID_EXPOSURE,
					  IMX386_EXPOSURE_MIN,
					  mode->height + vblank - IMX386_EXPOSURE_MARGIN,
					  IMX386_EXPOSURE_STEP, IMX386_DEFAULT_EXPOSURE);
	v4l2_ctrl_new_std(h, &imx386_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, IMX386_AGAIN_MIN,
			  IMX386_AGAIN_MAX, 1, IMX386_AGAIN_MIN);
	v4l2_ctrl_new_std_menu_items(h, &imx386_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx386_test_patterns) - 1, 0, 0,
				     imx386_test_patterns);
	imx->hflip = v4l2_ctrl_new_std(h, &imx386_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	imx->vflip = v4l2_ctrl_new_std(h, &imx386_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx->hflip)
		imx->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	if (imx->vflip)
		imx->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	v4l2_ctrl_new_fwnode_properties(h, &imx386_ctrl_ops, &props);
	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	imx->sd.ctrl_handler = h;
	return 0;
}

static int imx386_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = imx386_code(to_imx386(sd));
	return 0;
}

static int imx386_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx386_modes) ||
	    fse->code != imx386_code(to_imx386(sd)))
		return -EINVAL;
	fse->min_width = imx386_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx386_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

/* Move the controls to a mode, which starts at IMX386_DEFAULT_FPS */
static int imx386_set_mode(struct imx386 *imx, const struct imx386_mode *mode)
{
	unsigned int hblank = IMX386_LLP - mode->width;
	unsigned int vblank = imx386_default_vblank(mode);
	int exposure = imx->exposure->cur.val;
	int ret;

	imx->mode = mode;
	ret = __v4l2_ctrl_modify_range(imx->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(imx->link_freq, mode->link_freq);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(imx->hblank, hblank, hblank, 1, hblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(imx->vblank, mode->fll_min - mode->height,
					       IMX386_FLL_MAX - mode->height, 1, vblank);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(imx->vblank, vblank);
	/* The same blanking is another frame length now */
	if (!ret)
		ret = imx386_set_exposure_range(imx, vblank);
	/* The steps above can shorten an exposure that fits the new mode */
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(imx->exposure,
					 min_t(s64, exposure, imx->exposure->maximum));
	return ret;
}

static int imx386_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *f = v4l2_subdev_state_get_format(state, 0);
	struct imx386 *imx = to_imx386(sd);
	const struct imx386_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(imx386_modes, ARRAY_SIZE(imx386_modes), width, height,
				      fmt->format.width, fmt->format.height);

	f->code = imx386_code(imx);
	f->width = mode->width;
	f->height = mode->height;
	f->field = V4L2_FIELD_NONE;
	f->colorspace = V4L2_COLORSPACE_RAW;
	f->ycbcr_enc = V4L2_YCBCR_ENC_601;
	f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	f->xfer_func = V4L2_XFER_FUNC_NONE;
	fmt->format = *f;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || mode == imx->mode)
		return 0;

	return imx386_set_mode(imx, mode);
}

static int imx386_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX386_WIDTH;
		sel->r.height = IMX386_HEIGHT;
		return 0;
	}
	return -EINVAL;
}

static int imx386_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = { .width = imx386_modes[0].width, .height = imx386_modes[0].height },
	};

	return imx386_set_pad_format(sd, NULL, state, &fmt);
}

static int imx386_load(struct imx386 *imx)
{
	const struct imx386_mode *mode = imx->mode;
	int ret = 0;

	/* The tables survive a stop, but not a loss of power */
	if (imx->loaded == mode)
		return 0;
	if (!imx->loaded)
		cci_multi_reg_write(imx->regmap, imx386_init, ARRAY_SIZE(imx386_init), &ret);
	cci_multi_reg_write(imx->regmap, mode->regs, mode->num_regs, &ret);
	imx->loaded = ret ? NULL : mode;
	return ret;
}

static int imx386_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx386 *imx = to_imx386(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		return ret;

	ret = imx386_load(imx);
	if (ret)
		goto err_pm;
	ret = __v4l2_ctrl_handler_setup(&imx->ctrls);
	if (ret)
		goto err_pm;
	ret = cci_write(imx->regmap, IMX386_REG_MODE_SELECT, 1, NULL);
	if (ret)
		goto err_pm;

	/* the flips change the Bayer order */
	__v4l2_ctrl_grab(imx->hflip, true);
	__v4l2_ctrl_grab(imx->vflip, true);
	return 0;

err_pm:
	pm_runtime_put_autosuspend(sd->dev);
	return ret;
}

static int imx386_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct imx386 *imx = to_imx386(sd);

	cci_write(imx->regmap, IMX386_REG_MODE_SELECT, 0, NULL);
	__v4l2_ctrl_grab(imx->hflip, false);
	__v4l2_ctrl_grab(imx->vflip, false);
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_pad_ops imx386_pad_ops = {
	.enum_mbus_code = imx386_enum_mbus_code,
	.enum_frame_size = imx386_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx386_set_pad_format,
	.get_selection = imx386_get_selection,
	.enable_streams = imx386_enable_streams,
	.disable_streams = imx386_disable_streams,
};

static const struct v4l2_subdev_video_ops imx386_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_ops imx386_subdev_ops = {
	.video = &imx386_video_ops,
	.pad = &imx386_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx386_internal_ops = {
	.init_state = imx386_init_state,
};

/* Turn off the first @n supplies, last one first */
static void imx386_supplies_off(struct imx386 *imx, unsigned int n)
{
	while (n-- > 0) {
		regulator_disable(imx->supplies[n]);
		if (imx386_supplies[n].off_us)
			fsleep(imx386_supplies[n].off_us);
	}
}

static int imx386_power_on(struct device *dev)
{
	struct imx386 *imx = to_imx386(dev_get_drvdata(dev));
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(imx386_supplies); i++) {
		ret = regulator_enable(imx->supplies[i]);
		if (ret) {
			dev_err(dev, "cannot turn on %s: %d\n",
				imx386_supplies[i].name, ret);
			goto err_supplies;
		}
		if (imx386_supplies[i].on_us)
			fsleep(imx386_supplies[i].on_us);
	}

	ret = clk_prepare_enable(imx->mclk);
	if (ret) {
		dev_err(dev, "cannot turn on the clock: %d\n", ret);
		goto err_supplies;
	}
	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		goto err_clock;
	fsleep(1000);
	gpiod_set_value_cansleep(imx->reset, 1);
	fsleep(10000);

	return 0;

err_clock:
	clk_disable_unprepare(imx->mclk);
err_supplies:
	imx386_supplies_off(imx, i);
	return ret;
}

static int imx386_power_off(struct device *dev)
{
	struct imx386 *imx = to_imx386(dev_get_drvdata(dev));

	imx->loaded = NULL;
	gpiod_set_value_cansleep(imx->reset, 0);
	fsleep(1000);
	pinctrl_pm_select_sleep_state(dev);
	clk_disable_unprepare(imx->mclk);
	fsleep(1000);
	imx386_supplies_off(imx, ARRAY_SIZE(imx386_supplies));

	return 0;
}

static int imx386_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -ENXIO, "no endpoint\n");
	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "cannot parse the endpoint\n");
	if (vep.bus.mipi_csi2.num_data_lanes != IMX386_NUM_LANES)
		return dev_err_probe(dev, -EINVAL, "%u data lanes, not %u\n",
				     vep.bus.mipi_csi2.num_data_lanes, IMX386_NUM_LANES);
	return 0;
}

static int imx386_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx386 *imx;
	unsigned int i;
	u64 id = 0;
	int ret;

	imx = devm_kzalloc(dev, sizeof(*imx), GFP_KERNEL);
	if (!imx)
		return -ENOMEM;
	/* No clock into the sensor while it has no power */
	pinctrl_pm_select_sleep_state(dev);
	v4l2_i2c_subdev_init(&imx->sd, client, &imx386_subdev_ops);
	imx->mode = &imx386_modes[0];
	imx->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx->regmap))
		return PTR_ERR(imx->regmap);
	ret = imx386_check_endpoint(dev);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(imx386_supplies); i++) {
		const char *supply = imx386_supplies[i].name;

		imx->supplies[i] = devm_regulator_get(dev, supply);
		if (IS_ERR(imx->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(imx->supplies[i]), "%s\n",
					     supply);
	}
	imx->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);	/* high = run */
	if (IS_ERR(imx->reset))
		return dev_err_probe(dev, PTR_ERR(imx->reset), "reset gpio\n");
	imx->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx->mclk))
		return dev_err_probe(dev, PTR_ERR(imx->mclk), "clock\n");
	if (clk_get_rate(imx->mclk) != IMX386_MCLK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock runs at %lu Hz, not %u\n",
				     clk_get_rate(imx->mclk), IMX386_MCLK_RATE);

	ret = imx386_power_on(dev);
	if (ret)
		return ret;
	ret = cci_read(imx->regmap, IMX386_REG_ID, &id, NULL);
	if (!ret && id != IMX386_ID)
		ret = -ENODEV;
	if (ret) {
		dev_err(dev, "chip id 0x%llx: %d\n", id, ret);
		goto err_power;
	}

	ret = imx386_init_controls(imx);
	if (ret)
		goto err_power;
	imx->sd.internal_ops = &imx386_internal_ops;
	imx->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx->sd.entity, 1, &imx->pad);
	if (ret)
		goto err_ctrls;
	/* the flip controls update the active format under the control lock */
	imx->sd.state_lock = imx->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&imx->sd);
	if (ret)
		goto err_entity;

	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx->sd);
	if (ret)
		goto err_pm;
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&imx->sd);
err_entity:
	media_entity_cleanup(&imx->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx->ctrls);
err_power:
	imx386_power_off(dev);
	return ret;
}

static void imx386_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx386 *imx = to_imx386(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx386_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops imx386_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(imx386_power_off, imx386_power_on, NULL)
};

static const struct of_device_id imx386_of_match[] = {
	{ .compatible = "google,shiba-imx386" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx386_of_match);

static struct i2c_driver imx386_driver = {
	.driver = {
		.name = "imx386",
		.of_match_table = imx386_of_match,
		.pm = pm_ptr(&imx386_pm_ops),
		/* a running stream uses the pad of the sensor */
		.suppress_bind_attrs = true,
	},
	.probe = imx386_probe,
	.remove = imx386_remove,
};
module_i2c_driver(imx386_driver);

MODULE_DESCRIPTION("Sony IMX386 image sensor driver");
MODULE_LICENSE("GPL");
