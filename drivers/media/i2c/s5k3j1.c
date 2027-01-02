// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K3J1 image sensor, as fitted in the Pixel 8 (front camera).
 *
 * RAW10 over 4 D-PHY lanes, with the register tables of the vendor: the whole
 * array at 30 fps, and three modes for 60 fps.  Each frame also carries about a
 * quarter as many rows of phase-detect data on virtual channel 1, and two rows
 * of embedded data.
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

/* 16-bit registers on page 0x4000 (0xfcfc selects the page) */
#define S5K3J1_REG_ID		CCI_REG16(0x0000)
#define S5K3J1_ID		0x30a1
#define S5K3J1_REG_MODE_SELECT	CCI_REG16(0x0100)	/* high byte: stream; low: orientation */
#define S5K3J1_MODE_STREAM	0x0100
#define S5K3J1_REG_ORIENTATION	CCI_REG8(0x0101)	/* bit 0: h mirror, bit 1: v flip */
#define S5K3J1_REG_EXPOSURE	CCI_REG16(0x0202)
#define S5K3J1_REG_AGAIN	CCI_REG16(0x0204)
#define S5K3J1_REG_FLL		CCI_REG16(0x0340)
#define S5K3J1_REG_TEST_PATTERN	CCI_REG16(0x0600)

#define S5K3J1_NATIVE_WIDTH	3976
#define S5K3J1_NATIVE_HEIGHT	2736
#define S5K3J1_FLL_MAX		0xffff
#define S5K3J1_DEFAULT_FPS	30
#define S5K3J1_EXPOSURE_MIN	4
#define S5K3J1_EXPOSURE_STEP	2
#define S5K3J1_EXPOSURE_MARGIN	6
#define S5K3J1_DEFAULT_EXPOSURE	2000
#define S5K3J1_AGAIN_MIN	0x20	/* gain = code / 32 */
#define S5K3J1_AGAIN_MAX	0x200

/* The tables only fit this clock */
#define S5K3J1_MCLK_RATE	24576000
#define S5K3J1_NUM_LANES	4

/* Two bits per cycle on each lane */
enum s5k3j1_link {
	S5K3J1_LINK_1665,
	S5K3J1_LINK_2021,
	S5K3J1_LINK_946,
};

static const s64 s5k3j1_link_freq[] = {
	[S5K3J1_LINK_1665] = 832512000,		/* 24.576 MHz / 4 * 271 / 2 */
	[S5K3J1_LINK_2021] = 1010688000,	/* 24.576 MHz / 4 * 329 / 2 */
	[S5K3J1_LINK_946] = 473088000,		/* 24.576 MHz / 4 * 308 / 2 / 2 */
};

/*
 * In the order they are turned on, with the delay after each step. The main
 * camera of the Pixel 8 shares the I/O supply and has to be on before it.
 */
static const struct {
	const char *name;
	unsigned int on_us, off_us;
} s5k3j1_supplies[] = {
	{ "main-vana", 500 },
	{ "main-vdig", 750, 500 },
	{ "vddio", 0, 500 },
	{ "vana" },
	{ "vdig", 1000 },
};

static const struct cci_reg_sequence s5k3j1_reset[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6010), 0x0001 },
};

/* after a 3 ms wait; most of it is a patch for the firmware of the sensor */
static const struct cci_reg_sequence s5k3j1_init[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0x7971 },
	{ CCI_REG16(0x6218), 0x7150 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x90c8), 0x0000 },
	{ CCI_REG16(0x90ca), 0x0000 },
	{ CCI_REG16(0x90cc), 0x0000 },
	{ CCI_REG16(0x90ce), 0x0000 },
	{ CCI_REG16(0x90d0), 0x0549 },
	{ CCI_REG16(0x90d2), 0x0448 },
	{ CCI_REG16(0x90d4), 0x054a },
	{ CCI_REG16(0x90d6), 0xc1f8 },
	{ CCI_REG16(0x90d8), 0xbc06 },
	{ CCI_REG16(0x90da), 0x101a },
	{ CCI_REG16(0x90dc), 0xa1f8 },
	{ CCI_REG16(0x90de), 0xc006 },
	{ CCI_REG16(0x90e0), 0x00f0 },
	{ CCI_REG16(0x90e2), 0x65b8 },
	{ CCI_REG16(0x90e4), 0x2000 },
	{ CCI_REG16(0x90e6), 0x926c },
	{ CCI_REG16(0x90e8), 0x2000 },
	{ CCI_REG16(0x90ea), 0x6640 },
	{ CCI_REG16(0x90ec), 0x2000 },
	{ CCI_REG16(0x90ee), 0xda00 },
	{ CCI_REG16(0x90f0), 0x2de9 },
	{ CCI_REG16(0x90f2), 0xf041 },
	{ CCI_REG16(0x90f4), 0x0646 },
	{ CCI_REG16(0x90f6), 0x3a48 },
	{ CCI_REG16(0x90f8), 0x0d46 },
	{ CCI_REG16(0x90fa), 0x0268 },
	{ CCI_REG16(0x90fc), 0x140c },
	{ CCI_REG16(0x90fe), 0x97b2 },
	{ CCI_REG16(0x9100), 0x0022 },
	{ CCI_REG16(0x9102), 0x3946 },
	{ CCI_REG16(0x9104), 0x2046 },
	{ CCI_REG16(0x9106), 0x00f0 },
	{ CCI_REG16(0x9108), 0x79f8 },
	{ CCI_REG16(0x910a), 0x2946 },
	{ CCI_REG16(0x910c), 0x3046 },
	{ CCI_REG16(0x910e), 0x00f0 },
	{ CCI_REG16(0x9110), 0x7af8 },
	{ CCI_REG16(0x9112), 0x0122 },
	{ CCI_REG16(0x9114), 0x3946 },
	{ CCI_REG16(0x9116), 0x2046 },
	{ CCI_REG16(0x9118), 0x00f0 },
	{ CCI_REG16(0x911a), 0x70f8 },
	{ CCI_REG16(0x911c), 0x3148 },
	{ CCI_REG16(0x911e), 0xd0f8 },
	{ CCI_REG16(0x9120), 0x0c05 },
	{ CCI_REG16(0x9122), 0xb0f5 },
	{ CCI_REG16(0x9124), 0x805f },
	{ CCI_REG16(0x9126), 0x09d9 },
	{ CCI_REG16(0x9128), 0x2f48 },
	{ CCI_REG16(0x912a), 0x0088 },
	{ CCI_REG16(0x912c), 0x0028 },
	{ CCI_REG16(0x912e), 0x05d0 },
	{ CCI_REG16(0x9130), 0x2e49 },
	{ CCI_REG16(0x9132), 0x0220 },
	{ CCI_REG16(0x9134), 0xa1f8 },
	{ CCI_REG16(0x9136), 0x0201 },
	{ CCI_REG16(0x9138), 0xa1f8 },
	{ CCI_REG16(0x913a), 0x1401 },
	{ CCI_REG16(0x913c), 0xbde8 },
	{ CCI_REG16(0x913e), 0xf081 },
	{ CCI_REG16(0x9140), 0x10b5 },
	{ CCI_REG16(0x9142), 0x284c },
	{ CCI_REG16(0x9144), 0x0146 },
	{ CCI_REG16(0x9146), 0xd4f8 },
	{ CCI_REG16(0x9148), 0xec05 },
	{ CCI_REG16(0x914a), 0x04f2 },
	{ CCI_REG16(0x914c), 0xec54 },
	{ CCI_REG16(0x914e), 0x00f0 },
	{ CCI_REG16(0x9150), 0x5ff8 },
	{ CCI_REG16(0x9152), 0x2068 },
	{ CCI_REG16(0x9154), 0x00f0 },
	{ CCI_REG16(0x9156), 0x61f8 },
	{ CCI_REG16(0x9158), 0x00f0 },
	{ CCI_REG16(0x915a), 0x64f8 },
	{ CCI_REG16(0x915c), 0x2168 },
	{ CCI_REG16(0x915e), 0x0844 },
	{ CCI_REG16(0x9160), 0x2060 },
	{ CCI_REG16(0x9162), 0x10bd },
	{ CCI_REG16(0x9164), 0x2de9 },
	{ CCI_REG16(0x9166), 0xf84f },
	{ CCI_REG16(0x9168), 0x8246 },
	{ CCI_REG16(0x916a), 0x1d48 },
	{ CCI_REG16(0x916c), 0x8846 },
	{ CCI_REG16(0x916e), 0x1646 },
	{ CCI_REG16(0x9170), 0x8168 },
	{ CCI_REG16(0x9172), 0x9946 },
	{ CCI_REG16(0x9174), 0x0d0c },
	{ CCI_REG16(0x9176), 0x8fb2 },
	{ CCI_REG16(0x9178), 0x0a9c },
	{ CCI_REG16(0x917a), 0x0022 },
	{ CCI_REG16(0x917c), 0x3946 },
	{ CCI_REG16(0x917e), 0x2846 },
	{ CCI_REG16(0x9180), 0x00f0 },
	{ CCI_REG16(0x9182), 0x3cf8 },
	{ CCI_REG16(0x9184), 0x4b46 },
	{ CCI_REG16(0x9186), 0x3246 },
	{ CCI_REG16(0x9188), 0x4146 },
	{ CCI_REG16(0x918a), 0x5046 },
	{ CCI_REG16(0x918c), 0x0094 },
	{ CCI_REG16(0x918e), 0x00f0 },
	{ CCI_REG16(0x9190), 0x4ef8 },
	{ CCI_REG16(0x9192), 0x0122 },
	{ CCI_REG16(0x9194), 0x3946 },
	{ CCI_REG16(0x9196), 0x2846 },
	{ CCI_REG16(0x9198), 0x00f0 },
	{ CCI_REG16(0x919a), 0x30f8 },
	{ CCI_REG16(0x919c), 0x1248 },
	{ CCI_REG16(0x919e), 0x06eb },
	{ CCI_REG16(0x91a0), 0x4801 },
	{ CCI_REG16(0x91a2), 0x4088 },
	{ CCI_REG16(0x91a4), 0x201a },
	{ CCI_REG16(0x91a6), 0x401e },
	{ CCI_REG16(0x91a8), 0xc880 },
	{ CCI_REG16(0x91aa), 0xbde8 },
	{ CCI_REG16(0x91ac), 0xf88f },
	{ CCI_REG16(0x91ae), 0x10b5 },
	{ CCI_REG16(0x91b0), 0x0022 },
	{ CCI_REG16(0x91b2), 0xaff2 },
	{ CCI_REG16(0x91b4), 0xc301 },
	{ CCI_REG16(0x91b6), 0x0e48 },
	{ CCI_REG16(0x91b8), 0x00f0 },
	{ CCI_REG16(0x91ba), 0x3ef8 },
	{ CCI_REG16(0x91bc), 0x084c },
	{ CCI_REG16(0x91be), 0x0022 },
	{ CCI_REG16(0x91c0), 0xaff2 },
	{ CCI_REG16(0x91c2), 0x8301 },
	{ CCI_REG16(0x91c4), 0x2060 },
	{ CCI_REG16(0x91c6), 0x0b48 },
	{ CCI_REG16(0x91c8), 0x00f0 },
	{ CCI_REG16(0x91ca), 0x36f8 },
	{ CCI_REG16(0x91cc), 0x0022 },
	{ CCI_REG16(0x91ce), 0xaff2 },
	{ CCI_REG16(0x91d0), 0x6b01 },
	{ CCI_REG16(0x91d2), 0x6060 },
	{ CCI_REG16(0x91d4), 0x0848 },
	{ CCI_REG16(0x91d6), 0x00f0 },
	{ CCI_REG16(0x91d8), 0x2ff8 },
	{ CCI_REG16(0x91da), 0xa060 },
	{ CCI_REG16(0x91dc), 0x10bd },
	{ CCI_REG16(0x91de), 0x0000 },
	{ CCI_REG16(0x91e0), 0x2000 },
	{ CCI_REG16(0x91e2), 0x9260 },
	{ CCI_REG16(0x91e4), 0x2000 },
	{ CCI_REG16(0x91e6), 0x6640 },
	{ CCI_REG16(0x91e8), 0x2000 },
	{ CCI_REG16(0x91ea), 0xd900 },
	{ CCI_REG16(0x91ec), 0x4000 },
	{ CCI_REG16(0x91ee), 0xb000 },
	{ CCI_REG16(0x91f0), 0x0000 },
	{ CCI_REG16(0x91f2), 0xeeaf },
	{ CCI_REG16(0x91f4), 0x0000 },
	{ CCI_REG16(0x91f6), 0xd86b },
	{ CCI_REG16(0x91f8), 0x0000 },
	{ CCI_REG16(0x91fa), 0x01f5 },
	{ CCI_REG16(0x91fc), 0x49f2 },
	{ CCI_REG16(0x91fe), 0x417c },
	{ CCI_REG16(0x9200), 0xc0f2 },
	{ CCI_REG16(0x9202), 0x000c },
	{ CCI_REG16(0x9204), 0x6047 },
	{ CCI_REG16(0x9206), 0x4ef6 },
	{ CCI_REG16(0x9208), 0xaf6c },
	{ CCI_REG16(0x920a), 0xc0f2 },
	{ CCI_REG16(0x920c), 0x000c },
	{ CCI_REG16(0x920e), 0x6047 },
	{ CCI_REG16(0x9210), 0x4df2 },
	{ CCI_REG16(0x9212), 0x835c },
	{ CCI_REG16(0x9214), 0xc0f2 },
	{ CCI_REG16(0x9216), 0x000c },
	{ CCI_REG16(0x9218), 0x6047 },
	{ CCI_REG16(0x921a), 0x4df2 },
	{ CCI_REG16(0x921c), 0xb16c },
	{ CCI_REG16(0x921e), 0xc0f2 },
	{ CCI_REG16(0x9220), 0x000c },
	{ CCI_REG16(0x9222), 0x6047 },
	{ CCI_REG16(0x9224), 0x4df2 },
	{ CCI_REG16(0x9226), 0xc16c },
	{ CCI_REG16(0x9228), 0xc0f2 },
	{ CCI_REG16(0x922a), 0x000c },
	{ CCI_REG16(0x922c), 0x6047 },
	{ CCI_REG16(0x922e), 0x40f2 },
	{ CCI_REG16(0x9230), 0xf51c },
	{ CCI_REG16(0x9232), 0xc0f2 },
	{ CCI_REG16(0x9234), 0x000c },
	{ CCI_REG16(0x9236), 0x6047 },
	{ CCI_REG16(0x9238), 0x4bf6 },
	{ CCI_REG16(0x923a), 0x535c },
	{ CCI_REG16(0x923c), 0xc0f2 },
	{ CCI_REG16(0x923e), 0x000c },
	{ CCI_REG16(0x9240), 0x6047 },
	{ CCI_REG16(0x9242), 0x0000 },
	{ CCI_REG16(0x9244), 0x0000 },
	{ CCI_REG16(0x9246), 0x0000 },
	{ CCI_REG16(0x9248), 0x0000 },
	{ CCI_REG16(0x924a), 0x0000 },
	{ CCI_REG16(0x924c), 0x0000 },
	{ CCI_REG16(0x924e), 0x0000 },
	{ CCI_REG16(0x9250), 0x30a1 },
	{ CCI_REG16(0x9252), 0x01cb },
	{ CCI_REG16(0x9254), 0x0000 },
	{ CCI_REG16(0x9256), 0x0026 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e00), 0x0101 },
	{ CCI_REG16(0x0e50), 0x0101 },
	{ CCI_REG16(0x0e52), 0x00ff },
	{ CCI_REG16(0x0e54), 0xffff },
	{ CCI_REG16(0x0e56), 0x0100 },
	{ CCI_REG16(0x0e5c), 0x1619 },
	{ CCI_REG16(0x0e5e), 0xf46e },
	{ CCI_REG16(0x0e8e), 0x6220 },
	{ CCI_REG16(0x0ec0), 0x0101 },
	{ CCI_REG16(0x0ee4), 0x0101 },
	{ CCI_REG16(0x0ee6), 0x0004 },
	{ CCI_REG16(0x11b0), 0x0815 },
	{ CCI_REG16(0x11c2), 0x0815 },
	{ CCI_REG16(0x118c), 0x0100 },
	{ CCI_REG16(0x118e), 0x2710 },
	{ CCI_REG16(0x133a), 0x0101 },
	{ CCI_REG16(0x1342), 0x01ea },
	{ CCI_REG16(0x1348), 0x041a },
	{ CCI_REG16(0x13b4), 0x003c },
	{ CCI_REG16(0x13c6), 0x0002 },
	{ CCI_REG16(0x1426), 0x0003 },
	{ CCI_REG16(0x142c), 0x000a },
	{ CCI_REG16(0x16c6), 0x0011 },
	{ CCI_REG16(0x16cc), 0x0032 },
	{ CCI_REG16(0x2782), 0x01e0 },
	{ CCI_REG16(0x2784), 0x01ea },
	{ CCI_REG16(0x2788), 0x03c0 },
	{ CCI_REG16(0x278a), 0x03b8 },
	{ CCI_REG16(0x27a0), 0x08c0 },
	{ CCI_REG16(0x27a2), 0x08c0 },
	{ CCI_REG16(0x27f4), 0x003c },
	{ CCI_REG16(0x27f6), 0x003c },
	{ CCI_REG16(0x2806), 0x0002 },
	{ CCI_REG16(0x2808), 0x0002 },
	{ CCI_REG16(0x2866), 0x0003 },
	{ CCI_REG16(0x2868), 0x0004 },
	{ CCI_REG16(0x286c), 0x001a },
	{ CCI_REG16(0x286e), 0x0016 },
	{ CCI_REG16(0x2872), 0x001d },
	{ CCI_REG16(0x2a52), 0x0260 },
	{ CCI_REG16(0x2a54), 0x0197 },
	{ CCI_REG16(0x2a58), 0x026b },
	{ CCI_REG16(0x2a5a), 0x01a2 },
	{ CCI_REG16(0x2a5e), 0x0276 },
	{ CCI_REG16(0x2a60), 0x01ad },
	{ CCI_REG16(0x2a64), 0x0281 },
	{ CCI_REG16(0x2a66), 0x01b8 },
	{ CCI_REG16(0x2a6a), 0x028c },
	{ CCI_REG16(0x2a6c), 0x01c3 },
	{ CCI_REG16(0x2a70), 0x0297 },
	{ CCI_REG16(0x2a72), 0x01ce },
	{ CCI_REG16(0x2a76), 0x02a2 },
	{ CCI_REG16(0x2a78), 0x01d9 },
	{ CCI_REG16(0x2a7c), 0x02ad },
	{ CCI_REG16(0x2a7e), 0x01e4 },
	{ CCI_REG16(0x2a82), 0x02b8 },
	{ CCI_REG16(0x2a84), 0x01ef },
	{ CCI_REG16(0x2a88), 0x02c3 },
	{ CCI_REG16(0x2a8a), 0x0297 },
	{ CCI_REG16(0x2a8e), 0x02ce },
	{ CCI_REG16(0x2a90), 0x02a2 },
	{ CCI_REG16(0x2b06), 0x0053 },
	{ CCI_REG16(0x2b08), 0x001e },
	{ CCI_REG16(0x2b0c), 0x009b },
	{ CCI_REG16(0x2b0e), 0x0047 },
	{ CCI_REG16(0x2b12), 0x009b },
	{ CCI_REG16(0x3bc2), 0x0100 },
	{ CCI_REG16(0x3bd4), 0x3005 },
	{ CCI_REG16(0x3bd6), 0x0505 },
	{ CCI_REG16(0x3bd8), 0x070c },
	{ CCI_REG16(0x3bde), 0x0d0f },
	{ CCI_REG16(0x3be0), 0x0701 },
	{ CCI_REG16(0x3bfa), 0x19ec },
	{ CCI_REG16(0x3d2c), 0x8007 },
	{ CCI_REG16(0x3d2e), 0x000c },
	{ CCI_REG16(0x3d32), 0x0130 },
	{ CCI_REG16(0x3d34), 0x06c0 },
	{ CCI_REG16(0x3dc2), 0x06de },
	{ CCI_REG16(0x3dc4), 0x05a0 },
	{ CCI_REG16(0x3dc6), 0x076c },
	{ CCI_REG16(0x3dc8), 0x0064 },
	{ CCI_REG16(0x3dca), 0x076c },
	{ CCI_REG16(0x3dcc), 0x06e0 },
	{ CCI_REG16(0x3f6c), 0x0000 },
	{ CCI_REG16(0x3f92), 0x049e },
	{ CCI_REG16(0x3fa4), 0x0000 },
	{ CCI_REG16(0x3fdc), 0x0000 },
	{ CCI_REG16(0x5208), 0x0100 },
	{ CCI_REG16(0x520a), 0x0000 },
	{ CCI_REG16(0x5214), 0x0066 },
	{ CCI_REG16(0x521e), 0x0000 },
	{ CCI_REG16(0x5228), 0x0066 },
	{ CCI_REG16(0x5232), 0x0066 },
	{ CCI_REG16(0x523c), 0x0000 },
	{ CCI_REG16(0x5246), 0x0000 },
	{ CCI_REG16(0x5250), 0x0014 },
	{ CCI_REG16(0x525a), 0x0033 },
	{ CCI_REG16(0x5264), 0x0000 },
	{ CCI_REG16(0x526e), 0x0000 },
	{ CCI_REG16(0x5278), 0x0000 },
	{ CCI_REG16(0x5282), 0x0000 },
	{ CCI_REG16(0x528c), 0x001e },
	{ CCI_REG16(0x5296), 0x0033 },
	{ CCI_REG16(0x52ea), 0x0100 },
	{ CCI_REG16(0x52f6), 0x1000 },
	{ CCI_REG16(0x52f8), 0x1000 },
	{ CCI_REG16(0x52fa), 0x1000 },
	{ CCI_REG16(0x52fc), 0x1000 },
	{ CCI_REG16(0x52fe), 0x1000 },
	{ CCI_REG16(0x5300), 0x1000 },
	{ CCI_REG16(0x5302), 0x1000 },
	{ CCI_REG16(0x5304), 0x1000 },
	{ CCI_REG16(0x5306), 0x1000 },
	{ CCI_REG16(0x5308), 0x1000 },
	{ CCI_REG16(0x530a), 0x100c },
	{ CCI_REG16(0x530c), 0x1010 },
	{ CCI_REG16(0x530e), 0x1014 },
	{ CCI_REG16(0x5310), 0x101c },
	{ CCI_REG16(0x5312), 0x1028 },
	{ CCI_REG16(0x5394), 0x0003 },
	{ CCI_REG16(0x53b2), 0x0100 },
	{ CCI_REG16(0x53be), 0x0100 },
	{ CCI_REG16(0xd900), 0x0001 },
	{ CCI_REG16(0xd902), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0112), 0x0a0a },
	{ CCI_REG16(0x0116), 0x2b00 },
	{ CCI_REG16(0x0118), 0x0102 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x080e), 0x0306 },
	{ CCI_REG16(0x0810), 0x0705 },
	{ CCI_REG16(0x0812), 0x0a07 },
	{ CCI_REG16(0x0814), 0x1605 },
	{ CCI_REG16(0x0816), 0x0a00 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0x0b84), 0x0201 },
	{ CCI_REG16(0xf45c), 0x00ff },
	{ CCI_REG16(0xf462), 0x0015 },
	{ CCI_REG16(0xf464), 0x0016 },
	{ CCI_REG16(0xf466), 0x0013 },
	{ CCI_REG16(0xf46c), 0x0010 },
	{ CCI_REG16(0xf48a), 0x0020 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x651c), 0x0000 },
	{ CCI_REG16(0x0e38), 0x0400 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0a70), 0x0001 },
	{ CCI_REG16(0x0a72), 0x0100 },
	{ CCI_REG16(0x0a78), 0x0000 },
	{ CCI_REG16(0x0a7a), 0x0000 },
	{ CCI_REG16(0x0a7c), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6538), 0x0001 },
	{ CCI_REG16(0x653a), 0x0000 },
	{ CCI_REG16(0x5b7c), 0x0002 },
	{ CCI_REG16(0x5b84), 0x0008 },
};

static const struct cci_reg_sequence s5k3j1_3840x2736_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0d9c), 0x000a },
	{ CCI_REG16(0x0e5c), 0x1619 },
	{ CCI_REG16(0x0e5a), 0x001b },
	{ CCI_REG16(0x0e8a), 0x0145 },
	{ CCI_REG16(0x0ec0), 0x0101 },
	{ CCI_REG16(0x0ee2), 0x00a7 },
	{ CCI_REG16(0x1334), 0x0a01 },
	{ CCI_REG16(0x1336), 0x03f1 },
	{ CCI_REG16(0x2874), 0x0017 },
	{ CCI_REG16(0x2b14), 0x004e },
	{ CCI_REG16(0x3bc0), 0x0300 },
	{ CCI_REG16(0x3bde), 0x0d0f },
	{ CCI_REG16(0x3be2), 0x0102 },
	{ CCI_REG16(0x3be8), 0x0000 },
	{ CCI_REG16(0x3bea), 0x0880 },
	{ CCI_REG16(0x3bec), 0x4d04 },
	{ CCI_REG16(0x3bee), 0x0408 },
	{ CCI_REG16(0x3bfc), 0x02fd },
	{ CCI_REG16(0x3bfe), 0x22ef },
	{ CCI_REG16(0x3c00), 0x00a5 },
	{ CCI_REG16(0x3c04), 0x0637 },
	{ CCI_REG16(0x3d28), 0x48aa },
	{ CCI_REG16(0x3d2a), 0x0c4a },
	{ CCI_REG16(0x3d32), 0x0130 },
	{ CCI_REG16(0x3d36), 0x0101 },
	{ CCI_REG16(0x42e0), 0x0200 },
	{ CCI_REG16(0x4c84), 0x0000 },
	{ CCI_REG16(0x4c86), 0x0000 },
	{ CCI_REG16(0x4c88), 0x0000 },
	{ CCI_REG16(0x4c8a), 0x0000 },
	{ CCI_REG16(0x4c8c), 0x0000 },
	{ CCI_REG16(0x4c8e), 0x0000 },
	{ CCI_REG16(0x4c90), 0x0000 },
	{ CCI_REG16(0x4c92), 0x0000 },
	{ CCI_REG16(0x4c94), 0x0000 },
	{ CCI_REG16(0x4c96), 0x0000 },
	{ CCI_REG16(0x4c98), 0x0000 },
	{ CCI_REG16(0x4c9a), 0x0000 },
	{ CCI_REG16(0x4c9c), 0x0000 },
	{ CCI_REG16(0x4c9e), 0x0000 },
	{ CCI_REG16(0x4ca0), 0x0000 },
	{ CCI_REG16(0x4ca2), 0x0000 },
	{ CCI_REG16(0x4fc8), 0x0000 },
	{ CCI_REG16(0x4fca), 0x0000 },
	{ CCI_REG16(0x4fcc), 0x0000 },
	{ CCI_REG16(0x4fce), 0x0000 },
	{ CCI_REG16(0x4fd0), 0x0000 },
	{ CCI_REG16(0x4fd2), 0x0000 },
	{ CCI_REG16(0x4fd4), 0x0000 },
	{ CCI_REG16(0x4fd6), 0x0000 },
	{ CCI_REG16(0x4fd8), 0x0000 },
	{ CCI_REG16(0x4fda), 0x0000 },
	{ CCI_REG16(0x4fdc), 0x0000 },
	{ CCI_REG16(0x4fde), 0x0000 },
	{ CCI_REG16(0x4fe0), 0x0000 },
	{ CCI_REG16(0x4fe2), 0x0000 },
	{ CCI_REG16(0x4fe4), 0x0000 },
	{ CCI_REG16(0x4fe6), 0x0000 },
	{ CCI_REG16(0x53b0), 0x0100 },
	{ CCI_REG16(0x5a40), 0x0100 },
	{ CCI_REG16(0x5a42), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1894 },
	{ CCI_REG16(0x0300), 0x0005 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x00f7 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0001 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x010f },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0340), 0x0c80 },
	{ CCI_REG16(0x0342), 0x2100 },
	{ CCI_REG16(0x0344), 0x0088 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x1e87 },
	{ CCI_REG16(0x034a), 0x0aaf },
	{ CCI_REG16(0x034c), 0x0f00 },
	{ CCI_REG16(0x034e), 0x0ab0 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b80), 0x0100 },
	{ CCI_REG16(0x0b88), 0x0000 },
	{ CCI_REG16(0x0b8a), 0x0000 },
	{ CCI_REG16(0x0b8c), 0x0000 },
	{ CCI_REG16(0x0b8e), 0x0000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3j1_3840x2232_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0d9c), 0x000e },
	{ CCI_REG16(0x0e5c), 0x1619 },
	{ CCI_REG16(0x0e5a), 0x001b },
	{ CCI_REG16(0x0e8a), 0x0147 },
	{ CCI_REG16(0x0ec0), 0x0101 },
	{ CCI_REG16(0x0ee2), 0x0090 },
	{ CCI_REG16(0x1334), 0x0e01 },
	{ CCI_REG16(0x1336), 0x059c },
	{ CCI_REG16(0x2874), 0x0004 },
	{ CCI_REG16(0x2b14), 0x006e },
	{ CCI_REG16(0x3bc0), 0x0301 },
	{ CCI_REG16(0x3bde), 0x0d0f },
	{ CCI_REG16(0x3be2), 0x0102 },
	{ CCI_REG16(0x3be8), 0x0000 },
	{ CCI_REG16(0x3bea), 0x0880 },
	{ CCI_REG16(0x3bec), 0x4d04 },
	{ CCI_REG16(0x3bee), 0x0408 },
	{ CCI_REG16(0x3bfc), 0x00fd },
	{ CCI_REG16(0x3bfe), 0x22ef },
	{ CCI_REG16(0x3c00), 0x00a5 },
	{ CCI_REG16(0x3c04), 0x0617 },
	{ CCI_REG16(0x3d28), 0x488a },
	{ CCI_REG16(0x3d2a), 0x0c4a },
	{ CCI_REG16(0x3d32), 0x0130 },
	{ CCI_REG16(0x3d36), 0x0101 },
	{ CCI_REG16(0x42e0), 0x0200 },
	{ CCI_REG16(0x4c84), 0x0000 },
	{ CCI_REG16(0x4c86), 0x0000 },
	{ CCI_REG16(0x4c88), 0x0000 },
	{ CCI_REG16(0x4c8a), 0x0000 },
	{ CCI_REG16(0x4c8c), 0x0000 },
	{ CCI_REG16(0x4c8e), 0x0000 },
	{ CCI_REG16(0x4c90), 0x0000 },
	{ CCI_REG16(0x4c92), 0x0000 },
	{ CCI_REG16(0x4c94), 0x0000 },
	{ CCI_REG16(0x4c96), 0x0000 },
	{ CCI_REG16(0x4c98), 0x0000 },
	{ CCI_REG16(0x4c9a), 0x0000 },
	{ CCI_REG16(0x4c9c), 0x0000 },
	{ CCI_REG16(0x4c9e), 0x0000 },
	{ CCI_REG16(0x4ca0), 0x0000 },
	{ CCI_REG16(0x4ca2), 0x0000 },
	{ CCI_REG16(0x4fc8), 0x001a },
	{ CCI_REG16(0x4fca), 0x001a },
	{ CCI_REG16(0x4fcc), 0x001a },
	{ CCI_REG16(0x4fce), 0x001a },
	{ CCI_REG16(0x4fd0), 0x001a },
	{ CCI_REG16(0x4fd2), 0x001a },
	{ CCI_REG16(0x4fd4), 0x001a },
	{ CCI_REG16(0x4fd6), 0x001a },
	{ CCI_REG16(0x4fd8), 0x001a },
	{ CCI_REG16(0x4fda), 0x001a },
	{ CCI_REG16(0x4fdc), 0x001a },
	{ CCI_REG16(0x4fde), 0x001a },
	{ CCI_REG16(0x4fe0), 0x001a },
	{ CCI_REG16(0x4fe2), 0x001a },
	{ CCI_REG16(0x4fe4), 0x001a },
	{ CCI_REG16(0x4fe6), 0x001a },
	{ CCI_REG16(0x53b0), 0x0100 },
	{ CCI_REG16(0x5842), 0x0109 },
	{ CCI_REG16(0x5844), 0x0100 },
	{ CCI_REG16(0x5846), 0x0200 },
	{ CCI_REG16(0x5848), 0x0100 },
	{ CCI_REG16(0x5894), 0x0109 },
	{ CCI_REG16(0x5896), 0x0100 },
	{ CCI_REG16(0x5898), 0x0200 },
	{ CCI_REG16(0x589a), 0x0100 },
	{ CCI_REG16(0x5a40), 0x0000 },
	{ CCI_REG16(0x5a42), 0x0270 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1894 },
	{ CCI_REG16(0x0300), 0x0007 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x00b0 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x0149 },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0340), 0x0956 },
	{ CCI_REG16(0x0342), 0x1670 },
	{ CCI_REG16(0x0344), 0x0088 },
	{ CCI_REG16(0x0346), 0x00f4 },
	{ CCI_REG16(0x0348), 0x1e87 },
	{ CCI_REG16(0x034a), 0x09b3 },
	{ CCI_REG16(0x034c), 0x0f00 },
	{ CCI_REG16(0x034e), 0x08b8 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0004 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b80), 0x0100 },
	{ CCI_REG16(0x0b88), 0x0000 },
	{ CCI_REG16(0x0b8a), 0x0000 },
	{ CCI_REG16(0x0b8c), 0x0004 },
	{ CCI_REG16(0x0b8e), 0x08b8 },
	{ CCI_REG16(0x080e), 0x0508 },
	{ CCI_REG16(0x0810), 0x0906 },
	{ CCI_REG16(0x0812), 0x0d09 },
	{ CCI_REG16(0x0814), 0x1c06 },
	{ CCI_REG16(0x0816), 0x0c00 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3j1_1920x1368_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0d9c), 0x000e },
	{ CCI_REG16(0x0e5c), 0x1619 },
	{ CCI_REG16(0x0e5a), 0x001b },
	{ CCI_REG16(0x0e8a), 0x0147 },
	{ CCI_REG16(0x0ec0), 0x0101 },
	{ CCI_REG16(0x0ee2), 0x0030 },
	{ CCI_REG16(0x1334), 0x0e01 },
	{ CCI_REG16(0x1336), 0x0582 },
	{ CCI_REG16(0x2874), 0x0017 },
	{ CCI_REG16(0x2b14), 0x004e },
	{ CCI_REG16(0x3bc0), 0x0301 },
	{ CCI_REG16(0x3bde), 0x0d0f },
	{ CCI_REG16(0x3be2), 0x0102 },
	{ CCI_REG16(0x3be8), 0x0000 },
	{ CCI_REG16(0x3bea), 0x0880 },
	{ CCI_REG16(0x3bec), 0x4d04 },
	{ CCI_REG16(0x3bee), 0x0408 },
	{ CCI_REG16(0x3bfc), 0x00fd },
	{ CCI_REG16(0x3bfe), 0x22ef },
	{ CCI_REG16(0x3c00), 0x00a5 },
	{ CCI_REG16(0x3c04), 0x0617 },
	{ CCI_REG16(0x3d28), 0x488a },
	{ CCI_REG16(0x3d2a), 0x0c4a },
	{ CCI_REG16(0x3d32), 0x0130 },
	{ CCI_REG16(0x3d36), 0x0101 },
	{ CCI_REG16(0x42e0), 0x0200 },
	{ CCI_REG16(0x4c84), 0x0000 },
	{ CCI_REG16(0x4c86), 0x0000 },
	{ CCI_REG16(0x4c88), 0x0000 },
	{ CCI_REG16(0x4c8a), 0x0000 },
	{ CCI_REG16(0x4c8c), 0x0000 },
	{ CCI_REG16(0x4c8e), 0x0000 },
	{ CCI_REG16(0x4c90), 0x0000 },
	{ CCI_REG16(0x4c92), 0x0000 },
	{ CCI_REG16(0x4c94), 0x0000 },
	{ CCI_REG16(0x4c96), 0x0000 },
	{ CCI_REG16(0x4c98), 0x0000 },
	{ CCI_REG16(0x4c9a), 0x0000 },
	{ CCI_REG16(0x4c9c), 0x0000 },
	{ CCI_REG16(0x4c9e), 0x0000 },
	{ CCI_REG16(0x4ca0), 0x0000 },
	{ CCI_REG16(0x4ca2), 0x0000 },
	{ CCI_REG16(0x4fc8), 0x0000 },
	{ CCI_REG16(0x4fca), 0x0000 },
	{ CCI_REG16(0x4fcc), 0x0000 },
	{ CCI_REG16(0x4fce), 0x0000 },
	{ CCI_REG16(0x4fd0), 0x0000 },
	{ CCI_REG16(0x4fd2), 0x0000 },
	{ CCI_REG16(0x4fd4), 0x0000 },
	{ CCI_REG16(0x4fd6), 0x0000 },
	{ CCI_REG16(0x4fd8), 0x0000 },
	{ CCI_REG16(0x4fda), 0x0000 },
	{ CCI_REG16(0x4fdc), 0x0000 },
	{ CCI_REG16(0x4fde), 0x0000 },
	{ CCI_REG16(0x4fe0), 0x0000 },
	{ CCI_REG16(0x4fe2), 0x0000 },
	{ CCI_REG16(0x4fe4), 0x0000 },
	{ CCI_REG16(0x4fe6), 0x0000 },
	{ CCI_REG16(0x53b0), 0x0100 },
	{ CCI_REG16(0x5a40), 0x0100 },
	{ CCI_REG16(0x5a42), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1894 },
	{ CCI_REG16(0x0300), 0x0007 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0004 },
	{ CCI_REG16(0x0306), 0x00e7 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x010f },
	{ CCI_REG16(0x0312), 0x0001 },
	{ CCI_REG16(0x0340), 0x093a },
	{ CCI_REG16(0x0342), 0x1650 },
	{ CCI_REG16(0x0344), 0x0080 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x1ebf },
	{ CCI_REG16(0x034a), 0x0aaf },
	{ CCI_REG16(0x034c), 0x0780 },
	{ CCI_REG16(0x034e), 0x0558 },
	{ CCI_REG16(0x0350), 0x0008 },
	{ CCI_REG16(0x0352), 0x0000 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b80), 0x0100 },
	{ CCI_REG16(0x0b88), 0x0008 },
	{ CCI_REG16(0x0b8a), 0x0780 },
	{ CCI_REG16(0x0b8c), 0x0000 },
	{ CCI_REG16(0x0b8e), 0x0000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x6214), 0x7970 },
};

static const struct cci_reg_sequence s5k3j1_1920x1116_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0d9c), 0x000e },
	{ CCI_REG16(0x0e5c), 0x1619 },
	{ CCI_REG16(0x0e5a), 0x001b },
	{ CCI_REG16(0x0e8a), 0x0147 },
	{ CCI_REG16(0x0ec0), 0x0101 },
	{ CCI_REG16(0x0ee2), 0x0030 },
	{ CCI_REG16(0x1334), 0x0e01 },
	{ CCI_REG16(0x1336), 0x0582 },
	{ CCI_REG16(0x2874), 0x0017 },
	{ CCI_REG16(0x2b14), 0x004e },
	{ CCI_REG16(0x3bc0), 0x0301 },
	{ CCI_REG16(0x3bde), 0x0d0f },
	{ CCI_REG16(0x3be2), 0x0102 },
	{ CCI_REG16(0x3be8), 0x0000 },
	{ CCI_REG16(0x3bea), 0x0880 },
	{ CCI_REG16(0x3bec), 0x4d04 },
	{ CCI_REG16(0x3bee), 0x0408 },
	{ CCI_REG16(0x3bfc), 0x00fd },
	{ CCI_REG16(0x3bfe), 0x22ef },
	{ CCI_REG16(0x3c00), 0x00a5 },
	{ CCI_REG16(0x3c04), 0x0617 },
	{ CCI_REG16(0x3d28), 0x488a },
	{ CCI_REG16(0x3d2a), 0x0c4a },
	{ CCI_REG16(0x3d32), 0x0130 },
	{ CCI_REG16(0x3d36), 0x0101 },
	{ CCI_REG16(0x42e0), 0x0200 },
	{ CCI_REG16(0x4c84), 0x0000 },
	{ CCI_REG16(0x4c86), 0x0000 },
	{ CCI_REG16(0x4c88), 0x0000 },
	{ CCI_REG16(0x4c8a), 0x0000 },
	{ CCI_REG16(0x4c8c), 0x0000 },
	{ CCI_REG16(0x4c8e), 0x0000 },
	{ CCI_REG16(0x4c90), 0x0000 },
	{ CCI_REG16(0x4c92), 0x0000 },
	{ CCI_REG16(0x4c94), 0x0000 },
	{ CCI_REG16(0x4c96), 0x0000 },
	{ CCI_REG16(0x4c98), 0x0000 },
	{ CCI_REG16(0x4c9a), 0x0000 },
	{ CCI_REG16(0x4c9c), 0x0000 },
	{ CCI_REG16(0x4c9e), 0x0000 },
	{ CCI_REG16(0x4ca0), 0x0000 },
	{ CCI_REG16(0x4ca2), 0x0000 },
	{ CCI_REG16(0x4fc8), 0x0000 },
	{ CCI_REG16(0x4fca), 0x0000 },
	{ CCI_REG16(0x4fcc), 0x0000 },
	{ CCI_REG16(0x4fce), 0x0000 },
	{ CCI_REG16(0x4fd0), 0x0000 },
	{ CCI_REG16(0x4fd2), 0x0000 },
	{ CCI_REG16(0x4fd4), 0x0000 },
	{ CCI_REG16(0x4fd6), 0x0000 },
	{ CCI_REG16(0x4fd8), 0x0000 },
	{ CCI_REG16(0x4fda), 0x0000 },
	{ CCI_REG16(0x4fdc), 0x0000 },
	{ CCI_REG16(0x4fde), 0x0000 },
	{ CCI_REG16(0x4fe0), 0x0000 },
	{ CCI_REG16(0x4fe2), 0x0000 },
	{ CCI_REG16(0x4fe4), 0x0000 },
	{ CCI_REG16(0x4fe6), 0x0000 },
	{ CCI_REG16(0x53b0), 0x0100 },
	{ CCI_REG16(0x5842), 0x0109 },
	{ CCI_REG16(0x5844), 0x0100 },
	{ CCI_REG16(0x5846), 0x0200 },
	{ CCI_REG16(0x5848), 0x0100 },
	{ CCI_REG16(0x5894), 0x0109 },
	{ CCI_REG16(0x5896), 0x0100 },
	{ CCI_REG16(0x5898), 0x0200 },
	{ CCI_REG16(0x589a), 0x0100 },
	{ CCI_REG16(0x5a40), 0x0100 },
	{ CCI_REG16(0x5a42), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0136), 0x1894 },
	{ CCI_REG16(0x0300), 0x0007 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0004 },
	{ CCI_REG16(0x0306), 0x00e7 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x030e), 0x0004 },
	{ CCI_REG16(0x0310), 0x0134 },
	{ CCI_REG16(0x0312), 0x0002 },
	{ CCI_REG16(0x0340), 0x0686 },
	{ CCI_REG16(0x0342), 0x1fa0 },
	{ CCI_REG16(0x0344), 0x0080 },
	{ CCI_REG16(0x0346), 0x00f4 },
	{ CCI_REG16(0x0348), 0x1ebf },
	{ CCI_REG16(0x034a), 0x09b3 },
	{ CCI_REG16(0x034c), 0x0780 },
	{ CCI_REG16(0x034e), 0x045c },
	{ CCI_REG16(0x0350), 0x0008 },
	{ CCI_REG16(0x0352), 0x0002 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b80), 0x0100 },
	{ CCI_REG16(0x0b88), 0x0008 },
	{ CCI_REG16(0x0b8a), 0x0780 },
	{ CCI_REG16(0x0b8c), 0x0002 },
	{ CCI_REG16(0x0b8e), 0x0458 },
	{ CCI_REG16(0x080e), 0x0220 },
	{ CCI_REG16(0x0810), 0x032e },
	{ CCI_REG16(0x0812), 0x4c23 },
	{ CCI_REG16(0x0814), 0x0b1a },
	{ CCI_REG16(0x0816), 0x0500 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x6214), 0x7970 },
};

struct s5k3j1_mode {
	unsigned int width, height;
	u32 pixel_rate;
	enum s5k3j1_link link;
	unsigned int llp;
	unsigned int fll_min;
	struct v4l2_rect crop;	/* in the full array */
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

/* The first one is the default */
static const struct s5k3j1_mode s5k3j1_modes[] = {
	{
		.width = 3840, .height = 2736, .llp = 8448,
		/* 24.576 MHz / 3 * 247 / 5 * 4 / 2 */
		.pixel_rate = 809369600,
		.link = S5K3J1_LINK_1665,
		.fll_min = 3200,	/* 30 fps */
		.crop = { 68, 0, 3840, 2736 },
		.regs = s5k3j1_3840x2736_regs,
		.num_regs = ARRAY_SIZE(s5k3j1_3840x2736_regs),
	}, {
		/* Cropped to 16:9 */
		.width = 3840, .height = 2232, .llp = 5744,
		/* 24.576 MHz / 3 * 176 / 7 * 4 */
		.pixel_rate = 823881142,
		.link = S5K3J1_LINK_2021,
		.fll_min = 2390,	/* 60 fps */
		.crop = { 68, 248, 3840, 2232 },
		.regs = s5k3j1_3840x2232_regs,
		.num_regs = ARRAY_SIZE(s5k3j1_3840x2232_regs),
	}, {
		/* Binned 2x2 */
		.width = 1920, .height = 1368, .llp = 5712,
		/* 24.576 MHz / 4 * 231 / 7 * 4 */
		.pixel_rate = 811008000,
		.link = S5K3J1_LINK_1665,
		.fll_min = 2362,	/* 60 fps */
		.crop = { 80, 0, 3840, 2736 },
		.regs = s5k3j1_1920x1368_regs,
		.num_regs = ARRAY_SIZE(s5k3j1_1920x1368_regs),
	}, {
		/* Binned 2x2 and cropped to 16:9 */
		.width = 1920, .height = 1116, .llp = 8096,
		/* 24.576 MHz / 4 * 231 / 7 * 4 */
		.pixel_rate = 811008000,
		.link = S5K3J1_LINK_946,
		.fll_min = 1670,	/* 60 fps */
		.crop = { 80, 248, 3840, 2232 },
		.regs = s5k3j1_1920x1116_regs,
		.num_regs = ARRAY_SIZE(s5k3j1_1920x1116_regs),
	},
};

struct s5k3j1 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct regulator *supplies[ARRAY_SIZE(s5k3j1_supplies)];
	struct gpio_desc *reset;
	struct clk *mclk;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *pixel_rate, *link_freq, *hblank, *vblank, *exposure;
	struct v4l2_ctrl *hflip, *vflip;
	const struct s5k3j1_mode *mode;		/* of the active format */
	const struct s5k3j1_mode *loaded;	/* in the sensor since it was powered up */
};

/* Readout order by flip: index = vflip << 1 | hflip */
static const u32 s5k3j1_codes[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10, MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SGBRG10_1X10,
};

static const char * const s5k3j1_test_patterns[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade to Grey Color Bars",
	"PN9",
};

static inline struct s5k3j1 *to_s5k3j1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3j1, sd);
}

static unsigned int s5k3j1_orientation(const struct s5k3j1 *s5k)
{
	return s5k->hflip->val | s5k->vflip->val << 1;
}

/* The Bayer order with the flips asked for */
static u32 s5k3j1_code(const struct s5k3j1 *s5k)
{
	return s5k3j1_codes[s5k3j1_orientation(s5k)];
}

/* The longest exposure follows the frame length */
static int s5k3j1_set_exposure_range(struct s5k3j1 *s5k, unsigned int vblank)
{
	int max = s5k->mode->height + vblank - S5K3J1_EXPOSURE_MARGIN;

	return __v4l2_ctrl_modify_range(s5k->exposure, S5K3J1_EXPOSURE_MIN, max,
					S5K3J1_EXPOSURE_STEP,
					min(S5K3J1_DEFAULT_EXPOSURE, max));
}

static int s5k3j1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3j1 *s5k = container_of(ctrl->handler, struct s5k3j1, ctrls);
	struct device *dev = s5k->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_HFLIP || ctrl->id == V4L2_CID_VFLIP) {
		struct v4l2_subdev_state *state = v4l2_subdev_get_locked_active_state(&s5k->sd);

		v4l2_subdev_state_get_format(state, 0)->code = s5k3j1_code(s5k);
	}
	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = s5k3j1_set_exposure_range(s5k, ctrl->val);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5k->regmap, S5K3J1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5k->regmap, S5K3J1_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5k->regmap, S5K3J1_REG_FLL, s5k->mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(s5k->regmap, S5K3J1_REG_ORIENTATION, s5k3j1_orientation(s5k), &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(s5k->regmap, S5K3J1_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	}
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3j1_ctrl_ops = { .s_ctrl = s5k3j1_set_ctrl };

/* Blanking for S5K3J1_DEFAULT_FPS, or the shortest of a mode that is slower */
static unsigned int s5k3j1_default_vblank(const struct s5k3j1_mode *mode)
{
	unsigned int fll = mode->pixel_rate / (mode->llp * S5K3J1_DEFAULT_FPS);

	return max(fll, mode->fll_min) - mode->height;
}

static int s5k3j1_init_controls(struct s5k3j1 *s5k)
{
	const struct s5k3j1_mode *mode = s5k->mode;
	unsigned int hblank = mode->llp - mode->width;
	unsigned int vblank = s5k3j1_default_vblank(mode);
	struct v4l2_ctrl_handler *h = &s5k->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	/* How the module is mounted, for userspace to turn the image upright */
	ret = v4l2_fwnode_device_parse(s5k->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(h, 11);
	s5k->pixel_rate = v4l2_ctrl_new_std(h, NULL, V4L2_CID_PIXEL_RATE, mode->pixel_rate,
					    mode->pixel_rate, 1, mode->pixel_rate);
	if (s5k->pixel_rate)
		s5k->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s5k->link_freq = v4l2_ctrl_new_int_menu(h, NULL, V4L2_CID_LINK_FREQ,
						ARRAY_SIZE(s5k3j1_link_freq) - 1,
						mode->link, s5k3j1_link_freq);
	if (s5k->link_freq)
		s5k->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s5k->hblank = v4l2_ctrl_new_std(h, NULL, V4L2_CID_HBLANK, hblank, hblank, 1, hblank);
	if (s5k->hblank)
		s5k->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s5k->vblank = v4l2_ctrl_new_std(h, &s5k3j1_ctrl_ops, V4L2_CID_VBLANK,
					mode->fll_min - mode->height,
					S5K3J1_FLL_MAX - mode->height, 1, vblank);
	s5k->exposure = v4l2_ctrl_new_std(h, &s5k3j1_ctrl_ops, V4L2_CID_EXPOSURE,
					  S5K3J1_EXPOSURE_MIN,
					  mode->height + vblank - S5K3J1_EXPOSURE_MARGIN,
					  S5K3J1_EXPOSURE_STEP, S5K3J1_DEFAULT_EXPOSURE);
	v4l2_ctrl_new_std(h, &s5k3j1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, S5K3J1_AGAIN_MIN,
			  S5K3J1_AGAIN_MAX, 1, S5K3J1_AGAIN_MIN);
	v4l2_ctrl_new_std_menu_items(h, &s5k3j1_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3j1_test_patterns) - 1, 0, 0,
				     s5k3j1_test_patterns);
	s5k->hflip = v4l2_ctrl_new_std(h, &s5k3j1_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	s5k->vflip = v4l2_ctrl_new_std(h, &s5k3j1_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (s5k->hflip)
		s5k->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	if (s5k->vflip)
		s5k->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	v4l2_ctrl_new_fwnode_properties(h, &s5k3j1_ctrl_ops, &props);
	if (h->error) {
		ret = h->error;
		v4l2_ctrl_handler_free(h);
		return ret;
	}
	s5k->sd.ctrl_handler = h;
	return 0;
}

static int s5k3j1_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = s5k3j1_code(to_s5k3j1(sd));
	return 0;
}

static int s5k3j1_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5k3j1_modes) ||
	    fse->code != s5k3j1_code(to_s5k3j1(sd)))
		return -EINVAL;
	fse->min_width = s5k3j1_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5k3j1_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

/* Move the controls to a mode, which starts at S5K3J1_DEFAULT_FPS */
static int s5k3j1_set_mode(struct s5k3j1 *s5k, const struct s5k3j1_mode *mode)
{
	unsigned int hblank = mode->llp - mode->width;
	unsigned int vblank = s5k3j1_default_vblank(mode);
	int exposure = s5k->exposure->cur.val;
	int ret;

	s5k->mode = mode;
	ret = __v4l2_ctrl_modify_range(s5k->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(s5k->link_freq, mode->link);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(s5k->hblank, hblank, hblank, 1, hblank);
	if (!ret)
		ret = __v4l2_ctrl_modify_range(s5k->vblank, mode->fll_min - mode->height,
					       S5K3J1_FLL_MAX - mode->height, 1, vblank);
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(s5k->vblank, vblank);
	/* The same blanking is another frame length now */
	if (!ret)
		ret = s5k3j1_set_exposure_range(s5k, vblank);
	/* The steps above can shorten an exposure that fits the new mode */
	if (!ret)
		ret = __v4l2_ctrl_s_ctrl(s5k->exposure,
					 min_t(s64, exposure, s5k->exposure->maximum));
	return ret;
}

static int s5k3j1_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *f = v4l2_subdev_state_get_format(state, 0);
	struct s5k3j1 *s5k = to_s5k3j1(sd);
	const struct s5k3j1_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(s5k3j1_modes, ARRAY_SIZE(s5k3j1_modes), width, height,
				      fmt->format.width, fmt->format.height);

	f->code = s5k3j1_code(s5k);
	f->width = mode->width;
	f->height = mode->height;
	f->field = V4L2_FIELD_NONE;
	f->colorspace = V4L2_COLORSPACE_RAW;
	f->ycbcr_enc = V4L2_YCBCR_ENC_601;
	f->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	f->xfer_func = V4L2_XFER_FUNC_NONE;
	fmt->format = *f;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || mode == s5k->mode)
		return 0;

	return s5k3j1_set_mode(s5k, mode);
}

static int s5k3j1_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = s5k3j1_modes[0].crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3J1_NATIVE_WIDTH;
		sel->r.height = S5K3J1_NATIVE_HEIGHT;
		return 0;
	}
	return -EINVAL;
}

static int s5k3j1_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = s5k3j1_modes[0].width,
			.height = s5k3j1_modes[0].height,
		},
	};

	return s5k3j1_set_pad_format(sd, NULL, state, &fmt);
}

static int s5k3j1_load(struct s5k3j1 *s5k)
{
	int ret = 0;

	s5k->loaded = NULL;
	cci_multi_reg_write(s5k->regmap, s5k3j1_reset, ARRAY_SIZE(s5k3j1_reset), &ret);
	if (!ret)
		fsleep(3000);
	cci_multi_reg_write(s5k->regmap, s5k3j1_init, ARRAY_SIZE(s5k3j1_init), &ret);
	cci_multi_reg_write(s5k->regmap, s5k->mode->regs, s5k->mode->num_regs, &ret);
	if (!ret)
		s5k->loaded = s5k->mode;
	return ret;
}

static int s5k3j1_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5k3j1 *s5k = to_s5k3j1(sd);
	int ret;

	/*
	 * Some modes write registers that neither the others nor the init table
	 * set back, so another mode starts from a sensor that had no power.  If
	 * the power has to stay on, the reset in s5k3j1_load() is what is left.
	 */
	if (s5k->loaded && s5k->loaded != s5k->mode)
		pm_runtime_suspend(sd->dev);

	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret < 0)
		return ret;

	/* The tables survive a stop, but not a loss of power */
	if (s5k->loaded != s5k->mode) {
		ret = s5k3j1_load(s5k);
		if (ret)
			goto err_pm;
	}
	ret = __v4l2_ctrl_handler_setup(&s5k->ctrls);
	if (ret)
		goto err_pm;
	ret = cci_write(s5k->regmap, S5K3J1_REG_MODE_SELECT,
			S5K3J1_MODE_STREAM | s5k3j1_orientation(s5k), NULL);
	if (ret)
		goto err_pm;

	/* the flips change the Bayer order */
	__v4l2_ctrl_grab(s5k->hflip, true);
	__v4l2_ctrl_grab(s5k->vflip, true);
	return 0;

err_pm:
	pm_runtime_put_autosuspend(sd->dev);
	return ret;
}

static int s5k3j1_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5k3j1 *s5k = to_s5k3j1(sd);

	cci_write(s5k->regmap, S5K3J1_REG_MODE_SELECT, s5k3j1_orientation(s5k), NULL);
	__v4l2_ctrl_grab(s5k->hflip, false);
	__v4l2_ctrl_grab(s5k->vflip, false);
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_pad_ops s5k3j1_pad_ops = {
	.enum_mbus_code = s5k3j1_enum_mbus_code,
	.enum_frame_size = s5k3j1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3j1_set_pad_format,
	.get_selection = s5k3j1_get_selection,
	.enable_streams = s5k3j1_enable_streams,
	.disable_streams = s5k3j1_disable_streams,
};

static const struct v4l2_subdev_video_ops s5k3j1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_ops s5k3j1_subdev_ops = {
	.video = &s5k3j1_video_ops,
	.pad = &s5k3j1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3j1_internal_ops = {
	.init_state = s5k3j1_init_state,
};

/* Turn off the first @n supplies, last one first */
static void s5k3j1_supplies_off(struct s5k3j1 *s5k, unsigned int n)
{
	while (n-- > 0) {
		regulator_disable(s5k->supplies[n]);
		if (s5k3j1_supplies[n].off_us)
			fsleep(s5k3j1_supplies[n].off_us);
	}
}

static int s5k3j1_power_on(struct device *dev)
{
	struct s5k3j1 *s5k = to_s5k3j1(dev_get_drvdata(dev));
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(s5k3j1_supplies); i++) {
		ret = regulator_enable(s5k->supplies[i]);
		if (ret) {
			dev_err(dev, "cannot turn on %s: %d\n",
				s5k3j1_supplies[i].name, ret);
			goto err_supplies;
		}
		if (s5k3j1_supplies[i].on_us)
			fsleep(s5k3j1_supplies[i].on_us);
	}

	ret = clk_prepare_enable(s5k->mclk);
	if (ret) {
		dev_err(dev, "cannot turn on the clock: %d\n", ret);
		goto err_supplies;
	}
	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		goto err_clock;
	fsleep(1000);
	gpiod_set_value_cansleep(s5k->reset, 1);
	fsleep(8000);

	return 0;

err_clock:
	clk_disable_unprepare(s5k->mclk);
err_supplies:
	s5k3j1_supplies_off(s5k, i);
	return ret;
}

static int s5k3j1_power_off(struct device *dev)
{
	struct s5k3j1 *s5k = to_s5k3j1(dev_get_drvdata(dev));

	s5k->loaded = NULL;
	gpiod_set_value_cansleep(s5k->reset, 0);
	pinctrl_pm_select_sleep_state(dev);
	clk_disable_unprepare(s5k->mclk);
	fsleep(1000);
	s5k3j1_supplies_off(s5k, ARRAY_SIZE(s5k3j1_supplies));

	return 0;
}

static int s5k3j1_check_endpoint(struct device *dev)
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
	if (vep.bus.mipi_csi2.num_data_lanes != S5K3J1_NUM_LANES)
		return dev_err_probe(dev, -EINVAL, "%u data lanes, not %u\n",
				     vep.bus.mipi_csi2.num_data_lanes, S5K3J1_NUM_LANES);
	return 0;
}

static int s5k3j1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3j1 *s5k;
	unsigned int i;
	u64 id = 0;
	int ret;

	s5k = devm_kzalloc(dev, sizeof(*s5k), GFP_KERNEL);
	if (!s5k)
		return -ENOMEM;
	s5k->mode = &s5k3j1_modes[0];
	/* No clock into the sensor while it has no power */
	pinctrl_pm_select_sleep_state(dev);
	v4l2_i2c_subdev_init(&s5k->sd, client, &s5k3j1_subdev_ops);
	s5k->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k->regmap))
		return PTR_ERR(s5k->regmap);
	ret = s5k3j1_check_endpoint(dev);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(s5k3j1_supplies); i++) {
		const char *supply = s5k3j1_supplies[i].name;

		s5k->supplies[i] = devm_regulator_get(dev, supply);
		if (IS_ERR(s5k->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(s5k->supplies[i]), "%s\n",
					     supply);
	}
	s5k->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);	/* high = run */
	if (IS_ERR(s5k->reset))
		return dev_err_probe(dev, PTR_ERR(s5k->reset), "reset gpio\n");
	s5k->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s5k->mclk))
		return dev_err_probe(dev, PTR_ERR(s5k->mclk), "clock\n");
	if (clk_get_rate(s5k->mclk) != S5K3J1_MCLK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock runs at %lu Hz, not %u\n",
				     clk_get_rate(s5k->mclk), S5K3J1_MCLK_RATE);

	ret = s5k3j1_power_on(dev);
	if (ret)
		return ret;
	ret = cci_read(s5k->regmap, S5K3J1_REG_ID, &id, NULL);
	if (!ret && id != S5K3J1_ID)
		ret = -ENODEV;
	if (ret) {
		dev_err(dev, "chip id 0x%llx: %d\n", id, ret);
		goto err_power;
	}

	ret = s5k3j1_init_controls(s5k);
	if (ret)
		goto err_power;
	s5k->sd.internal_ops = &s5k3j1_internal_ops;
	s5k->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s5k->sd.entity, 1, &s5k->pad);
	if (ret)
		goto err_ctrls;
	/* the flip controls update the active format under the control lock */
	s5k->sd.state_lock = s5k->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s5k->sd);
	if (ret)
		goto err_entity;

	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k->sd);
	if (ret)
		goto err_pm;
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&s5k->sd);
err_entity:
	media_entity_cleanup(&s5k->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s5k->ctrls);
err_power:
	s5k3j1_power_off(dev);
	return ret;
}

static void s5k3j1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3j1 *s5k = to_s5k3j1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k3j1_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops s5k3j1_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(s5k3j1_power_off, s5k3j1_power_on, NULL)
};

static const struct of_device_id s5k3j1_of_match[] = {
	{ .compatible = "google,shiba-s5k3j1" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3j1_of_match);

static struct i2c_driver s5k3j1_driver = {
	.driver = {
		.name = "s5k3j1",
		.of_match_table = s5k3j1_of_match,
		.pm = pm_ptr(&s5k3j1_pm_ops),
		/* a running stream uses the pad of the sensor */
		.suppress_bind_attrs = true,
	},
	.probe = s5k3j1_probe,
	.remove = s5k3j1_remove,
};
module_i2c_driver(s5k3j1_driver);

MODULE_DESCRIPTION("Samsung S5K3J1 image sensor driver");
MODULE_LICENSE("GPL");
