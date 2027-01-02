// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung ExynosAuto DRM Display Port driver
 *
 * Copyright (C) 2018 Samsung Electronics Co.Ltd
 */
#include <linux/unaligned.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of_graph.h>
#include <linux/phy/phy.h>
#include <linux/of_device.h>
#include <linux/usb/typec_mux.h>
#include <video/of_display_timing.h>
#include <video/videomode.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>

#include <drm/drm_atomic_helper.h>	/* drm_atomic_helperxxx */

#include <drm/display/drm_hdmi_helper.h>
#include <drm/drm_edid.h>
#include <linux/hdmi.h>
#include <drm/display/drm_dp_helper.h>
#include <drm/display/drm_dp_mst_helper.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/display/drm_hdmi_audio_helper.h>

#include <drm/drm_of.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_bridge_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_probe_helper.h>
#include <sound/asoundef.h>
#include <sound/hdmi-codec.h>
#include <sound/pcm.h>

#include "exynos9_decon.h"
#include "exynos_drm_crtc.h"
#include "exynos_drm_dp.h"

/*
 * Copyright (C) 2019 Samsung Electronics Co.Ltd
 */
#include <linux/delay.h> /* udelay */
#include <linux/err.h> /* EBUSY, EINVAL */
#include <linux/export.h> /* EXPORT_SYMBOL */
#include <linux/io.h> /* for use 'readl()', 'writel()' functions */
#include <linux/kernel.h> /* DIV_ROUND_CLOSEST */
#include <linux/printk.h> /* pr_xxx */
#include <linux/types.h> /* uint32_t, __iomem, ... */
#include <video/mipi_display.h>
#include <drm/drm_mipi_dsi.h> /* MIPI_DSI_* */
#include <linux/iopoll.h> /* readx_poll_timeout_atomic */

#define MAX_LANE				4
#define DP_STREAM_START_RETRIES			3

#define SYSTEM_DEVICE_VERSION			(0x0000)
#define DEVICE_VERSION				(0xFFFFFFFF << 0)

#define SYSTEM_SW_RESET_CONTROL			(0x0004)
#define SW_RESET				(0x01 << 0)

#define SYSTEM_CLK_CONTROL			(0x0008)
#define GFMUX_STATUS_TXCLK			(0x03 << 8)
#define GFMUX_STATUS_TXCLK_ON			(0x02)
/*
 * Both halves of the glitch-free mux, 0 selecting OSC and 1 the PHY's TX
 * clock. Older DP links spelled these TXCLK_SEL and TXCLK_SEL_MODE.
 */
#define GFCLKMUX_SEL_10				(0x01 << 5)
#define GFCLKMUX_SEL_20				(0x01 << 4)
#define GFCLKMUX_SEL				(GFCLKMUX_SEL_10 | GFCLKMUX_SEL_20)
#define OSC_CLK_SEL				(0x01 << 0)

/* 0x000C is the link bandwidth on older DP links, the OSC Q-channel here */
#define SYSTEM_OSCLK_QCH_FUNCTION_ENABLE	(0x000C)
#define OSCCLK_QCH_FUNC_EN			(0x01 << 0)

#define SYSTEM_MAIN_LINK_LANE_COUNT		(0x0010)
#define LANE_COUNT_SET			        (0x07 << 0)

#define SYSTEM_SW_FUNCTION_ENABLE		(0x0014)
#define SW_FUNC_EN			        (0x01 << 0)

#define SYSTEM_COMMON_FUNCTION_ENABLE		(0x0018)
#define HDCP22_FUNC_EN				(0x01 << 4)
#define HDCP13_FUNC_EN				(0x01 << 3)
#define GTC_FUNC_EN				(0x01 << 2)
#define PCS_FUNC_EN				(0x01 << 1)
#define AUX_FUNC_EN				(0x01 << 0)

#define SYSTEM_SST1_FUNCTION_ENABLE		(0x001C)
#define SST1_LH_PWR_ON_STATUS			(0x01 << 5)
#define SST1_LH_PWR_ON				(0x01 << 4)
#define SST1_AUDIO_FIFO_FUNC_EN			(0x01 << 2)
#define SST1_AUDIO_FUNC_EN			(0x01 << 1)
#define SST1_VIDEO_FUNC_EN			(0x01 << 0)

#define SYSTEM_SST2_FUNCTION_ENABLE		(0x0020)

#define SYSTEM_SST3_FUNCTION_ENABLE		(0x0030)

#define SYSTEM_SST4_FUNCTION_ENABLE		(0x0034)

#define SYSTEM_MISC_CONTROL			(0x0024)
#define MISC_CTRL_EN				(0x01 << 1)
#define HDCP_HPD_RST				(0x01 << 0)

#define SYSTEM_HPD_CONTROL			(0x0028)
#define HPD_HDCP				(0x01 << 30)
#define HPD_DEGLITCH_COUNT			(0x3FFF << 16)
#define HPD_STATUS				(0x01 << 8)
#define HPD_EVENT_UNPLUG			(0x01 << 7)
#define HPD_EVENT_PLUG				(0x01 << 6)
#define HPD_EVENT_IRQ				(0x01 << 5)
#define HPD_EVENT_CTRL_EN			(0x01 << 4)
#define HPD_FORCE				(0x01 << 1)
#define HPD_FORCE_EN				(0x01 << 0)

#define SYSTEM_PLL_LOCK_CONTROL			(0x002C)
#define PLL_LOCK_STATUS				(0x01 << 4)
#define PLL_LOCK_FORCE				(0x01 << 3)
#define PLL_LOCK_FORCE_EN			(0x01 << 2)

/* OSC clock dividers. _v is the DPOSC rate in MHz. */
#define OSC_CLK_DIV_HPD				(0x0050)
#define HPD_EVENT_CLK_COUNT			(0x7FFFF << 0)
#define HPD_EVENT_CLK_COUNT_VAL(_v)		(((_v) * 2000) & 0x7FFFF)

#define OSC_CLK_DIV_HDCP_10US			(0x0054)
#define I2C_GEN10US_TIMER			(0xFFF << 0)
#define I2C_GEN10US_TIMER_VAL(_v)		(((_v) * 10 - 1) & 0xFFF)

#define OSC_CLK_DIV_GTC_1MS			(0x0058)
#define GTC_1MS_OSC_CLK_COUNT			(0x3FFFF << 0)
#define GTC_1MS_OSC_CLK_COUNT_VAL(_v)		(((_v) * 1000 - 1) & 0x3FFFF)

#define OSC_CLK_DIV_AUX_1US			(0x005C)
#define AUX_1US_OSC_CLK_COUNT			(0xFF << 0)
#define AUX_1US_OSC_CLK_COUNT_VAL(_v)		(((_v) - 1) & 0xFF)

#define OSC_CLK_DIV_AUX_MAN_UI			(0x0060)
#define AUX_MAN_UI_OSC_CLK_COUNT		(0xFF << 0)
#define AUX_MAN_UI_OSC_CLK_COUNT_VAL(_v)	((((_v) * 5 / 10) - 1) & 0xFF)

#define OSC_CLK_DIV_AUX_10US			(0x0064)
#define AUX_10US_OSC_CLK_COUNT			(0xFFF << 0)
#define AUX_10US_OSC_CLK_COUNT_VAL(_v)		(((_v) * 10) & 0xFFF)

#define SYSTEM_INTERRUPT_CONTROL		(0x0100)
#define SW_INTR_CTRL				(0x01 << 1)
#define INTR_POL				(0x01 << 0)

#define SYSTEM_INTERRUPT_REQUEST		(0x0104)
#define IRQ_MST					(0x01 << 3)
#define IRQ_STR2				(0x01 << 2)
#define IRQ_STR1				(0x01 << 1)
#define IRQ_COMMON				(0x01 << 0)

#define SYSTEM_IRQ_COMMON_STATUS		(0x0108)
#define HDCP_ENC_EN_CHG				(0x01 << 22)
#define HDCP_LINK_CHK_FAIL			(0x01 << 21)
#define HDCP_R0_CHECK_FLAG			(0x01 << 20)
#define HDCP_BKSV_RDY				(0x01 << 19)
#define HDCP_SHA_DONE				(0x01 << 18)
#define HDCP_AUTH_STATE_CHG			(0x01 << 17)
#define HDCP_AUTH_DONE				(0x01 << 16)
#define HPD_IRQ_FLAG				(0x01 << 11)
#define HPD_CHG					(0x01 << 10)
#define HPD_LOST				(0x01 << 9)
#define HPD_PLUG_INT				(0x01 << 8)
#define AUX_REPLY_RECEIVED			(0x01 << 5)
#define AUX_ERR					(0x01 << 4)
#define PLL_LOCK_CHG				(0x01 << 1)
#define SW_INTR					(0x01 << 0)

#define SYSTEM_IRQ_COMMON_STATUS_MASK		(0x010C)
#define MST_BUF_OVERFLOW_MASK			(0x01 << 23)
#define HDCP_ENC_EN_CHG_MASK			(0x01 << 22)
#define HDCP_LINK_CHK_FAIL_MASK			(0x01 << 21)
#define HDCP_R0_CHECK_FLAG_MASK			(0x01 << 20)
#define HDCP_BKSV_RDY_MASK			(0x01 << 19)
#define HDCP_SHA_DONE_MASK			(0x01 << 18)
#define HDCP_AUTH_STATE_CHG_MASK		(0x01 << 17)
#define HDCP_AUTH_DONE_MASK			(0x01 << 16)
#define HPD_IRQ_MASK				(0x01 << 11)
#define HPD_CHG_MASK				(0x01 << 10)
#define HPD_LOST_MASK				(0x01 << 9)
#define HPD_PLUG_MASK				(0x01 << 8)
#define AUX_REPLY_RECEIVED_MASK			(0x01 << 5)
#define AUX_ERR_MASK				(0x01 << 4)
#define PLL_LOCK_CHG_MASK			(0x01 << 1)
#define SW_INTR_MASK				(0x01 << 0)

#define SYSTEM_DEBUG				(0x0200)
#define AUX_HPD_CONTROL				(0x01 << 2)
#define CLKGATE_DISABLE				(0x01 << 1)

#define SYSTEM_DEBUG_LH_PCH			(0x0204)
#define SST4_LH_PSTATE				(0x01 << 28)
#define SST4_LH_PCH_FSM_STATE			(0x0F << 24)
#define SST3_LH_PSTATE				(0x01 << 20)
#define SST3_LH_PCH_FSM_STATE			(0x0F << 16)
#define SST2_LH_PSTATE				(0x01 << 12)
#define SST2_LH_PCH_FSM_STATE			(0x0F << 8)
#define SST1_LH_PSTATE				(0x01 << 4)
#define SST1_LH_PCH_FSM_STATE			(0x0F << 0)

#define AUX_CONTROL				(0x1000)
#define AUX_POWER_DOWN				(0x01 << 16)
#define AUX_REPLY_TIMER_MODE			(0x03 << 12)
#define AUX_REPLY_TIMER_VAL(_v_)		((_v_) << 12)
#define AUX_RETRY_TIMER				(0x07 << 8)
#define AUX_PN_INV				(0x01 << 1)
#define REG_MODE_SEL				(0x01 << 0)

#define AUX_TRANSACTION_START			(0x1004)
#define AUX_TRAN_START				(0x01 << 0)

#define AUX_BUFFER_CLEAR			(0x1008)
#define AUX_BUF_CLR				(0x01 << 0)

#define AUX_ADDR_ONLY_COMMAND			(0x100C)
#define ADDR_ONLY_CMD				(0x01 << 0)

#define AUX_REQUEST_CONTROL			(0x1010)
#define REQ_COMM				(0x0F << 28)
#define REQ_COMM_VAL(_v_)			((_v_) << 28)
#define REQ_ADDR				(0xFFFFF << 8)
#define REQ_ADDR_VAL(_v_)			((_v_) << 8)
#define REQ_LENGTH				(0x3F << 0)

#define AUX_COMMAND_CONTROL			(0x1014)
#define DEFER_CTRL_EN				(0x01 << 8)
#define DEFER_COUNT				(0x7F << 0)

#define AUX_MONITOR_1				(0x1018)
#define AUX_BUF_DATA_COUNT			(0x7F << 24)
#define AUX_DETECTED_PERIOD_MON			(0x1FF << 12)
#define AUX_CMD_STATUS				(0x0F << 8)
#define AUX_CMD_STATUS_GET(_v)			(((_v) >> 8) & 0x0F)
#define AUX_CMD_STATUS_TIMEOUT_ERROR		(0x02)
#define AUX_RX_COMM				(0x0F << 4)
#define AUX_LAST_MODE				(0x01 << 3)
#define AUX_BUSY				(0x01 << 2)
#define AUX_REQ_WAIT_GRANT			(0x01 << 1)
#define AUX_REQ_SIGNAL				(0x01 << 0)

#define AUX_MONITOR_2				(0x101C)
#define AUX_ERROR_NUMBER			(0xFF << 0)

#define AUX_TX_DATA_SET0			(0x1030)
#define TX_DATA_3				(0xFF << 24)
#define TX_DATA_2				(0xFF << 16)
#define TX_DATA_1				(0xFF << 8)
#define TX_DATA_0				(0xFF << 0)

#define AUX_TX_DATA_SET1			(0x1034)
#define TX_DATA_7				(0xFF << 24)
#define TX_DATA_6				(0xFF << 16)
#define TX_DATA_5				(0xFF << 8)
#define TX_DATA_4				(0xFF << 0)

#define AUX_TX_DATA_SET2			(0x1038)
#define TX_DATA_11				(0xFF << 24)
#define TX_DATA_10				(0xFF << 16)
#define TX_DATA_9				(0xFF << 8)
#define TX_DATA_8				(0xFF << 0)

#define AUX_TX_DATA_SET3			(0x103C)
#define TX_DATA_15				(0xFF << 24)
#define TX_DATA_14				(0xFF << 16)
#define TX_DATA_13				(0xFF << 8)
#define TX_DATA_12				(0xFF << 0)

#define AUX_RX_DATA_SET0			(0x1040)
#define RX_DATA_3				(0xFF << 24)
#define RX_DATA_2				(0xFF << 16)
#define RX_DATA_1				(0xFF << 8)
#define RX_DATA_0				(0xFF << 0)

#define AUX_RX_DATA_SET1			(0x1044)
#define RX_DATA_7				(0xFF << 24)
#define RX_DATA_6				(0xFF << 16)
#define RX_DATA_5				(0xFF << 8)
#define RX_DATA_4				(0xFF << 0)

#define AUX_RX_DATA_SET2			(0x1048)
#define RX_DATA_11				(0xFF << 24)
#define RX_DATA_10				(0xFF << 16)
#define RX_DATA_9				(0xFF << 8)
#define RX_DATA_8				(0xFF << 0)

#define AUX_RX_DATA_SET3			(0x104C)
#define RX_DATA_15				(0xFF << 24)
#define RX_DATA_14				(0xFF << 16)
#define RX_DATA_13				(0xFF << 8)
#define RX_DATA_12				(0xFF << 0)

#define GTC_CONTROL				(0x1100)
#define GTC_DELTA_ADJ_EN			(0x01 << 2)
#define IMPL_OPTION				(0x01 << 1)
#define GTC_TX_MASTER				(0x01 << 0)

#define GTC_WORK_ENABLE				(0x1104)
#define GTC_WORK_EN				(0x01 << 0)

#define GTC_TIME_CONTROL			(0x1108)
#define TIME_PERIOD_SEL				(0x03 << 28)
#define TIME_PERIOD_FRACTIONAL			(0xFFFFF << 8)
#define TIME_PERIOD_INT1			(0x0F << 4)
#define TIME_PERIOD_INT2			(0x0F << 0)

#define GTC_ATTEMPT_CONTROL			(0x110C)
#define GTC_STATE_CHANGE_CTRL			(0x01 << 8)
#define NUM_GTC_ATTEMPT				(0xFF << 0)

#define GTC_TX_VALUE_MONITOR			(0x1110)
#define GTC_TX_VAL				(0xFFFFFFFF << 0)

#define GTC_RX_VALUE_MONITOR			(0x1114)
#define GTC_RX_VAL				(0xFFFFFFFF << 0)

#define GTC_STATUS_MONITOR			(0x1118)
#define FREQ_ADJ_10_3				(0xFF << 8)
#define FREQ_ADJ_2_0				(0x07 << 5)
#define TXGTC_LOCK_DONE_FLAG			(0x01 << 1)
#define RXGTC_LOCK_DONE_FLAG			(0x01 << 0)

#define AUX_GTC_DEBUG				(0x1200)
#define DEBUG_STATE_SEL				(0xFF << 8)
#define DEBUG_STATE				(0xFF << 0)

#define MST_ENABLE				(0x2000)
#define MST_EN					(0x01 << 0)

#define MST_VC_PAYLOAD_UPDATE_FLAG		(0x2004)
#define VC_PAYLOAD_UPDATE_FLAG			(0x01 << 0)

#define MST_STREAM_1_ENABLE			(0x2010)
#define STRM_1_EN				(0x01 << 0)

#define MST_STREAM_1_HDCP_CTRL			(0x2014)
#define STRM_1_HDCP22_TYPE			(0x01 << 1)
#define STRM_1_HDCP_EN				(0x01 << 0)

#define MST_STREAM_1_X_VALUE			(0x2018)
#define MST_STREAM_X_VALUE(sst_id)		(MST_STREAM_1_X_VALUE + (0x10 * (sst_id)))
#define STRM_VALUE				(0xFF << 0)

#define MST_STREAM_1_Y_VALUE			(0x201C)
#define MST_STREAM_Y_VALUE(sst_id)		(MST_STREAM_1_Y_VALUE + (0x10 * (sst_id)))

#define MST_VC_PAYLOAD_ID_TIMESLOT_01_08	(0x2050)
#define VC_PAYLOAD_ID_TIMESLOT_01		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_02		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_03		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_04		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_05		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_06		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_07		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_08		(0x03 << 0)
#define VC_PAYLOAD_ID_MASK(mask)		(~(0x07 << (mask)))

#define MST_VC_PAYLOAD_ID_TIMESLOT_09_16	(0x2054)
#define VC_PAYLOAD_ID_TIMESLOT_09		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_10		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_11		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_12		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_13		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_14		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_15		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_16		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_17_24	(0x2058)
#define VC_PAYLOAD_ID_TIMESLOT_17		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_18		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_19		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_20		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_21		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_22		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_23		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_24		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_25_32	(0x205C)
#define VC_PAYLOAD_ID_TIMESLOT_25		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_26		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_27		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_28		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_29		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_30		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_31		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_32		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_33_40	(0x2060)
#define VC_PAYLOAD_ID_TIMESLOT_33		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_34		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_35		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_36		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_37		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_38		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_39		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_40		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_41_48	(0x2064)
#define VC_PAYLOAD_ID_TIMESLOT_41		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_42		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_43		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_44		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_45		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_46		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_47		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_48		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_49_56	(0x2068)
#define VC_PAYLOAD_ID_TIMESLOT_49		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_50		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_51		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_52		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_53		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_54		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_55		(0x03 << 4)
#define VC_PAYLOAD_ID_TIMESLOT_56		(0x03 << 0)

#define MST_VC_PAYLOAD_ID_TIMESLOT_57_63	(0x206C)
#define VC_PAYLOAD_ID_TIMESLOT_57		(0x03 << 28)
#define VC_PAYLOAD_ID_TIMESLOT_58		(0x03 << 24)
#define VC_PAYLOAD_ID_TIMESLOT_59		(0x03 << 20)
#define VC_PAYLOAD_ID_TIMESLOT_60		(0x03 << 16)
#define VC_PAYLOAD_ID_TIMESLOT_61		(0x03 << 12)
#define VC_PAYLOAD_ID_TIMESLOT_62		(0x03 << 8)
#define VC_PAYLOAD_ID_TIMESLOT_63		(0x03 << 4)

#define MST_ETC_OPTION				(0x2070)
#define ALLOCATE_TIMESLOT_CHECK_TO_ACT		(0x01 << 1)
#define HDCP22_LVP_TYPE				(0x01 << 0)

#define MST_BUF_STATUS				(0x2064)
#define STRM_2_BUF_OVERFLOW			(0x01 << 5)
#define STRM_1_BUF_OVERFLOW			(0x01 << 4)
#define STRM_2_BUF_OVERFLOW_CLEAR		(0x01 << 1)
#define STRM_1_BUF_OVERFLOW_CLEAR		(0x01 << 0)

#define PCS_CONTROL				(0x3000)
#define FEC_READY				(0x01 << 9)
#define FEC_FUNC_EN				(0x01 << 8)
#define LINK_TRAINING_PATTERN_SET		(0x07 << 4)
#define LINK_TRAINING_PATTERN_SET_VAL(_v_)	((_v_) << 4)
#define BYTE_SWAP				(0x01 << 3)
#define BIT_SWAP				(0x01 << 2)
#define SCRAMBLE_RESET_VALUE			(0x01 << 1)
#define SCRAMBLE_BYPASS				(0x01 << 0)

#define PCS_LANE_CONTROL			(0x3004)
#define LANE_DATA_INV_EN			(0x01 << 20)
#define LANE3_DATA_INV				(0x01 << 19)
#define LANE2_DATA_INV				(0x01 << 18)
#define LANE1_DATA_INV				(0x01 << 17)
#define LANE0_DATA_INV				(0x01 << 16)
#define LANE3_MAP				(0x03 << 12)
#define LANE3_MAP_VAL(_v_)			((_v_) << 12)
#define LANE2_MAP				(0x03 << 8)
#define LANE2_MAP_VAL(_v_)			((_v_) << 8)
#define LANE1_MAP				(0x03 << 4)
#define LANE1_MAP_VAL(_v_)			((_v_) << 4)
#define LANE0_MAP				(0x03 << 0)

#define PCS_TEST_PATTERN_CONTROL		(0x3008)
#define TEST_PATTERN				(0x3F << 8)
#define LINK_QUALITY_PATTERN_SET		(0x07 << 0)

#define PCS_TEST_PATTERN_SET0			(0x300C)
#define TEST_80BIT_PATTERN_SET0			(0xFFFFFFFF << 0)

#define PCS_TEST_PATTERN_SET1			(0x3010)
#define TEST_80BIT_PATTERN_SET1			(0xFFFFFFFF << 0)

#define PCS_TEST_PATTERN_SET2			(0x3014)
#define TEST_80BIT_PATTERN_SET2			(0xFFFF << 0)

/* The handshake with the Synopsys PHY. Samsung-PHY parts have no such block. */
#define PCS_SNPS_PHY_DATAPATH_CONTROL		(0x3200)
#define SNPS_TX_DATA_EN				(0x0F << 16)
#define SNPS_TX_CLK_RDY				(0x0F << 8)
#define SNPS_TX_CLK_EN				(0x0F << 0)

#define PCS_DEBUG_CONTROL			(0x3018)
#define FEC_FLIP_CDADJ_CODES_CASE4		(0x01 << 6)
#define FEC_FLIP_CDADJ_CODES_CASE2		(0x01 << 5)
#define FEC_DECODE_EN_4TH_SEL			(0x01 << 4)
#define FEC_DECODE_DIS_4TH_SEL			(0x01 << 3)
#define PRBS7_OPTION				(0x01 << 2)
#define DISABLE_AUTO_RESET_ENCODE		(0x01 << 1)
#define PRBS31_EN				(0x01 << 0)

#define PCS_HBR2_EYE_SR_CONTROL			(0x3020)
#define HBR2_EYE_SR_CTRL			(0x03 << 16)
#define HBR2_EYE_SR_COUNT			(0xFFFF << 0)

#define PCS_SA_CRC_CONTROL_1			(0x3100)
#define SA_CRC_CLEAR				(0x01 << 13)
#define SA_CRC_SW_COMPARE			(0x01 << 12)
#define SA_CRC_LN3_PASS				(0x01 << 11)
#define SA_CRC_LN2_PASS				(0x01 << 10)
#define SA_CRC_LN1_PASS				(0x01 << 9)
#define SA_CRC_LN0_PASS				(0x01 << 8)
#define SA_CRC_LN3_FAIL				(0x01 << 7)
#define SA_CRC_LN2_FAIL				(0x01 << 6)
#define SA_CRC_LN1_FAIL				(0x01 << 5)
#define SA_CRC_LN0_FAIL				(0x01 << 4)
#define SA_CRC_LANE_3_ENABLE			(0x01 << 3)
#define SA_CRC_LANE_2_ENABLE			(0x01 << 2)
#define SA_CRC_LANE_1_ENABLE			(0x01 << 1)
#define SA_CRC_LANE_0_ENABLE			(0x01 << 0)

#define PCS_SA_CRC_CONTROL_2			(0x3104)
#define SA_CRC_LN0_REF				(0xFFFF << 16)
#define SA_CRC_LN0_RESULT			(0xFFFF << 0)

#define PCS_SA_CRC_CONTROL_3			(0x3108)
#define SA_CRC_LN1_REF				(0xFFFF << 16)
#define SA_CRC_LN1_RESULT			(0xFFFF << 0)

#define PCS_SA_CRC_CONTROL_4			(0x310C)
#define SA_CRC_LN2_REF				(0xFFFF << 16)
#define SA_CRC_LN2_RESULT			(0xFFFF << 0)

#define PCS_SA_CRC_CONTROL_5			(0x3110)
#define SA_CRC_LN3_REF				(0xFFFF << 16)
#define SA_CRC_LN3_RESULT			(0xFFFF << 0)

#define HDCP13_STATUS				(0x4000)
#define REAUTH_REQUEST				(0x01 << 7)
#define AUTH_FAIL				(0x01 << 6)
#define HW_1ST_AUTHEN_PASS			(0x01 << 5)
#define BKSV_VALID				(0x01 << 3)
#define ENCRYPT					(0x01 << 2)
#define HW_AUTHEN_PASS				(0x01 << 1)
#define AKSV_VALID				(0x01 << 0)

#define HDCP13_CONTROL_0			(0x4004)
#define SW_STORE_AN				(0x01 << 7)
#define SW_RX_REPEATER				(0x01 << 6)
#define HW_RE_AUTHEN				(0x01 << 5)
#define SW_AUTH_OK				(0x01 << 4)
#define HW_AUTH_EN				(0x01 << 3)
#define HDCP13_ENC_EN				(0x01 << 2)
#define HW_1ST_PART_ATHENTICATION_EN		(0x01 << 1)
#define HW_2ND_PART_ATHENTICATION_EN		(0x01 << 0)

#define HDCP13_CONTROL_1			(0x4008)
#define DPCD_REV_1_2				(0x01 << 3)
#define HW_AUTH_POLLING_MODE			(0x01 << 1)
#define HDCP_INT				(0x01 << 0)

#define HDCP13_AKSV_0				(0x4010)
#define AKSV0					(0xFFFFFFFF << 0)

#define HDCP13_AKSV_1				(0x4014)
#define AKSV1					(0xFF << 0)

#define HDCP13_AN_0				(0x4018)
#define AN0					(0xFFFFFFFF << 0)

#define HDCP13_AN_1				(0x401C)
#define AN1					(0xFFFFFFFF << 0)

#define HDCP13_BKSV_0				(0x4020)
#define BKSV0					(0xFFFFFFFF << 0)

#define HDCP13_BKSV_1				(0x4024)
#define BKSV1					(0xFF << 0)

#define HDCP13_R0_REG				(0x4028)
#define R0					(0xFFFF << 0)

#define HDCP13_BCAPS				(0x4030)
#define BCAPS					(0xFF << 0)

#define HDCP13_BINFO_REG			(0x4034)
#define BINFO					(0xFF << 0)

#define HDCP13_DEBUG_CONTROL			(0x4038)
#define CHECK_KSV				(0x01 << 2)
#define REVOCATION_CHK_DONE			(0x01 << 1)
#define HW_SKIP_RPT_ZERO_DEV			(0x01 << 0)

#define HDCP13_AUTH_DBG				(0x4040)
#define DDC_STATE				(0x07 << 5)
#define AUTH_STATE				(0x1F << 0)

#define HDCP13_ENC_DBG				(0x4044)
#define ENC_STATE				(0x07 << 3)

#define HDCP13_AM0_0				(0x4048)
#define AM0_0					(0xFFFFFFFF << 0)

#define HDCP13_AM0_1				(0x404C)
#define AM0_1					(0xFFFFFFFF << 0)

#define HDCP13_WAIT_R0_TIME			(0x4054)
#define HW_WRITE_AKSV_WAIT			(0xFF << 0)

#define HDCP13_LINK_CHK_TIME			(0x4058)
#define LINK_CHK_TIMER				(0xFF << 0)

#define HDCP13_REPEATER_READY_WAIT_TIME		(0x405C)
#define HW_RPTR_RDY_TIMER			(0xFF << 0)

#define HDCP13_READY_POLL_TIME			(0x4060)
#define POLLING_TIMER_TH			(0xFF << 0)

#define HDCP13_STREAM_ID_ENCRYPTION_CONTROL	(0x4068)
#define STRM_ID_ENC_UPDATE			(0x01 << 7)
#define STRM_ID_ENC				(0x7F << 0)

#define HDCP22_SYS_EN				(0x4400)
#define SYSTEM_ENABLE				(0x01 << 0)

#define HDCP22_CONTROL				(0x4404)
#define HDCP22_BYPASS_MODE			(0x01 << 1)
#define HDCP22_ENC_EN				(0x01 << 0)

#define HDCP22_CONTROL				(0x4404)
#define HDCP22_BYPASS_MODE			(0x01 << 1)
#define HDCP22_ENC_EN				(0x01 << 0)

#define HDCP22_STREAM_TYPE			(0x4454)
#define STREAM_TYPE				(0x01 << 0)

#define HDCP22_LVP				(0x4460)
#define LINK_VERIFICATION_PATTERN		(0xFFFF << 0)

#define HDCP22_LVP_GEN				(0x4464)
#define LVP_GEN					(0x01 << 0)

#define HDCP22_LVP_CNT_KEEP			(0x4468)
#define LVP_COUNT_KEEP_ENABLE			(0x01 << 0)

#define HDCP22_LANE_DECODE_CTRL			(0x4470)
#define ENHANCED_FRAMING_MODE			(0x01 << 3)
#define LVP_EN_DECODE_ENABLE			(0x01 << 2)
#define ENCRYPTION_SIGNAL_DECODE_ENABLE		(0x01 << 1)
#define LANE_DECODE_ENABLE			(0x01 << 0)

#define HDCP22_SR_VALUE				(0x4480)
#define SR_VALUE				(0xFF << 0)

#define HDCP22_CP_VALUE				(0x4484)
#define CP_VALUE				(0xFF << 0)

#define HDCP22_BF_VALUE				(0x4488)
#define BF_VALUE				(0xFF << 0)

#define HDCP22_BS_VALUE				(0x448C)
#define BS_VALUE				(0xFF << 0)

#define HDCP22_RIV_XOR				(0x4490)
#define RIV_XOR_LOCATION			(0x01 << 0)

#define HDCP22_RIV_0				(0x4500)
#define RIV_KEY_0				(0xFFFFFFFF << 0)

#define HDCP22_RIV_1				(0x4504)
#define RIV_KEY_1				(0xFFFFFFFF << 0)

#define SST1_MAIN_CONTROL			(0x5000)
#define MVID_MODE				(0x01 << 11)
#define MAUD_MODE				(0x01 << 10)
#define MVID_UPDATE_RATE			(0x03 << 8)
#define VIDEO_MODE				(0x01 << 6)
#define ENHANCED_MODE				(0x01 << 5)
#define ODD_TU_CONTROL				(0x01 << 4)

#define SST1_MAIN_FIFO_CONTROL			(0x5004)
#define CLEAR_AUDIO_FIFO			(0x01 << 3)
#define CLEAR_PIXEL_MAPPING_FIFO		(0x01 << 2)
#define CLEAR_MAPI_FIFO				(0x01 << 1)
#define CLEAR_GL_DATA_FIFO			(0x01 << 0)

#define SST1_GNS_CONTROL			(0x5008)
#define RS_CTRL					(0x01 << 0)

#define SST1_SR_CONTROL				(0x500C)
#define SR_COUNT_RESET_VALUE			(0x1FF << 16)
#define SR_REPLACE_BS_COUNT			(0x1F << 4)
#define SR_START_CTRL				(0x01 << 1)
#define SR_REPLACE_BS_EN			(0x01 << 0)

#define SST1_INTERRUPT_MONITOR			(0x5020)
#define INT_STATE				(0x01 << 0)

#define SST1_INTERRUPT_STATUS_SET0		(0x5024)
#define VSC_SDP_TX_INCOMPLETE			(0x01 << 9)
#define MAPI_FIFO_UNDER_FLOW			(0x01 << 8)
#define VSYNC_DET				(0x01 << 7)

#define SST1_INTERRUPT_STATUS_SET1		(0x5028)
#define AFIFO_UNDER				(0x01 << 7)
#define AFIFO_OVER				(0x01 << 6)

#define SST1_INTERRUPT_MASK_SET0		(0x502C)
#define VSC_SDP_TX_INCOMPLETE_MASK		(0x01 << 9)
#define MAPI_FIFO_UNDER_FLOW_MASK		(0x01 << 8)
#define VSYNC_DET_MASK				(0x01 << 7)

#define SST1_INTERRUPT_MASK_SET1		(0x5030)
#define AFIFO_UNDER_MASK			(0x01 << 7)
#define AFIFO_OVER_MASK				(0x01 << 6)

#define SST1_MVID_CALCULATION_CONTROL		(0x5040)
#define MVID_GEN_FILTER_TH			(0xFF << 8)
#define MVID_GEN_FILTER_EN			(0x01 << 0)

#define SST1_MVID_MASTER_MODE			(0x5044)
#define MVID_MASTER				(0xFFFFFFFF << 0)

#define SST1_NVID_MASTER_MODE			(0x5048)
#define NVID_MASTER				(0xFFFFFFFF << 0)

#define SST1_MVID_SFR_CONFIGURE			(0x504C)
#define MVID_SFR_CONFIG				(0xFFFFFF << 0)

#define SST1_NVID_SFR_CONFIGURE			(0x5050)
#define NVID_SFR_CONFIG				(0xFFFFFF << 0)

#define SST1_MVID_MONITOR			(0x5054)
#define MVID_MON				(0xFFFFFF << 0)

#define SST1_MAUD_CALCULATION_CONTROL		(0x5058)
#define M_AUD_GEN_FILTER_TH			(0xFF << 8)
#define M_AUD_GEN_FILTER_EN			(0x01 << 0)

#define SST1_MAUD_MASTER_MODE			(0x505C)
#define MAUD_MASTER				(0xFFFFFFFF << 0)

#define SST1_NAUD_MASTER_MODE			(0x5060)
#define NAUD_MASTER				(0xFFFFFF << 0)

#define SST1_MAUD_SFR_CONFIGURE			(0x5064)
#define MAUD_SFR_CONFIG				(0xFFFFFF << 0)

#define SST1_NAUD_SFR_CONFIGURE			(0x5068)
#define NAUD_SFR_CONFIG				(0xFFFFFF << 0)

#define SST1_NARROW_BLANK_CONTROL		(0x506C)
#define NARROW_BLANK_EN				(0x01 << 1)
#define VIDEO_FIFO_FLUSH_DISABLE		(0x01 << 0)

#define SST1_LOW_TU_CONTROL			(0x5070)
#define NULL_TU_CONTROL				(0x01 << 1)
#define HALF_FREQUENCY_CONTROL			(0x01 << 0)

#define SST1_ACTIVE_SYMBOL_INTEGER_FEC_OFF	(0x5080)
#define ACTIVE_SYMBOL_INTEGER_FEC_OFF		(0x3F << 0)

#define SST1_ACTIVE_SYMBOL_FRACTION_FEC_OFF	(0x5084)
#define ACTIVE_SYMBOL_FRACTION_FEC_OFF		(0x3FFFFFFF << 0)

#define SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_OFF	(0x5088)
#define ACTIVE_SYMBOL_THRESHOLD_FEC_OFF		(0x0F << 0)

#define SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_OFF	(0x508C)
#define ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_OFF	(0x01 << 0)

#define SST1_ACTIVE_SYMBOL_INTEGER_FEC_ON	(0x5090)
#define ACTIVE_SYMBOL_INTEGER_FEC_ON		(0x3F << 0)

#define SST1_ACTIVE_SYMBOL_FRACTION_FEC_ON	(0x5094)
#define ACTIVE_SYMBOL_FRACTION_FEC_ON		(0x3FFFFFFF << 0)

#define SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_ON	(0x5098)
#define ACTIVE_SYMBOL_THRESHOLD_FEC_ON		(0x0F << 0)

#define SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_ON	(0x509C)
#define ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_ON	(0x01 << 0)

#define SST1_FEC_DISABLE_SEND_CONTROL		(0x5100)
#define FEC_DISABLE_SEND_CONTROL		(0x01 << 0)

#define SST1_VIDEO_CONTROL			(0x5400)
#define STRM_VALID_MON				(0x01 << 10)
#define STRM_VALID_FORCE			(0x01 << 9)
#define STRM_VALID_CTRL				(0x01 << 8)
#define DYNAMIC_RANGE_MODE			(0x01 << 7)
#define DYNAMIC_RANGE_VAL(_v_)			((_v_) << 7)
#define BPC					(0x07 << 4)
#define BPC_VAL(_v_)				((_v_) << 4)
#define COLOR_FORMAT				(0x03 << 2)
#define VSYNC_POLARITY				(0x01 << 1)
#define VSYNC_POLARITY_VAL(_v_)			((_v_) << 1)
#define HSYNC_POLARITY				(0x01 << 0)

#define SST1_VIDEO_ENABLE			(0x5404)
#define VIDEO_EN				(0x01 << 0)

#define SST1_VIDEO_MASTER_TIMING_GEN		(0x5408)
#define VIDEO_MASTER_TIME_GEN			(0x01 << 0)

#define SST1_VIDEO_MUTE				(0x540C)
#define VIDEO_MUTE				(0x01 << 0)

#define SST1_VIDEO_FIFO_THRESHOLD_CONTROL	(0x5410)
#define GL_FIFO_TH_CTRL				(0x01 << 5)
#define GL_FIFO_TH_VALUE			(0x1F << 0)

#define SST1_VIDEO_HORIZONTAL_TOTAL_PIXELS	(0x5414)
#define H_TOTAL_MASTER				(0xFFFFFFFF << 0)

#define SST1_VIDEO_VERTICAL_TOTAL_PIXELS	(0x5418)
#define V_TOTAL_MASTER				(0xFFFFFFFF << 0)

#define SST1_VIDEO_HORIZONTAL_FRONT_PORCH	(0x541C)
#define H_F_PORCH_MASTER			(0xFFFFFFFF << 0)

#define SST1_VIDEO_HORIZONTAL_BACK_PORCH	(0x5420)
#define H_B_PORCH_MASTER			(0xFFFFFFFF << 0)

#define SST1_VIDEO_HORIZONTAL_ACTIVE		(0x5424)
#define H_ACTIVE_MASTER				(0xFFFFFFFF << 0)

#define SST1_VIDEO_VERTICAL_FRONT_PORCH		(0x5428)
#define V_F_PORCH_MASTER			(0xFFFFFFFF << 0)

#define SST1_VIDEO_VERTICAL_BACK_PORCH		(0x542C)
#define V_B_PORCH_MASTER			(0xFFFFFFFF << 0)

#define SST1_VIDEO_VERTICAL_ACTIVE		(0x5430)
#define V_ACTIVE_MASTER				(0xFFFFFFFF << 0)

#define SST1_VIDEO_DSC_STREAM_CONTROL_0		(0x5434)
#define DSC_ENABLE				(0x01 << 4)
#define SLICE_COUNT_PER_LINE			(0x07 << 0)

#define SST1_VIDEO_DSC_STREAM_CONTROL_1		(0x5438)
#define CHUNK_SIZE_1				(0xFFFF << 16)
#define CHUNK_SIZE_0				(0xFFFF << 0)

#define SST1_VIDEO_DSC_STREAM_CONTROL_2		(0x543C)
#define CHUNK_SIZE_3				(0xFFFF << 16)
#define CHUNK_SIZE_2				(0xFFFF << 0)

#define SST1_VIDEO_BIST_CONTROL			(0x5450)
#define CTS_BIST_EN				(0x01 << 17)
#define CTS_BIST_TYPE				(0x03 << 15)
#define CTS_BIST_TYPE_VAL(_v_)			((_v_) << 15)
#define BIST_PRBS7_SEED				(0x7F << 8)
#define BIST_USER_DATA_EN			(0x01 << 4)
#define BIST_EN					(0x01 << 3)
#define BIST_WIDTH				(0x01 << 2)
#define BIST_TYPE				(0x03 << 0)

#define SST1_VIDEO_BIST_USER_DATA_R		(0x5454)
#define BIST_USER_DATA_R			(0x3FF << 0)

#define SST1_VIDEO_BIST_USER_DATA_G		(0x5458)
#define BIST_USER_DATA_G			(0x3FF << 0)

#define SST1_VIDEO_BIST_USER_DATA_B		(0x545C)
#define BIST_USER_DATA_B			(0x3FF << 0)

#define SST1_VIDEO_DEBUG_FSM_STATE		(0x5460)
#define DATA_PACK_FSM_STATE			(0x3F << 16)
#define LINE_FSM_STATE				(0x07 << 8)
#define PIXEL_FSM_STATE				(0x07 << 0)

#define SST1_VIDEO_DEBUG_MAPI			(0x5464)
#define MAPI_UNDERFLOW_STATUS			(0x01 << 0)

#define SST1_VIDEO_DEBUG_ACTV_SYM_STEP_CNTL	(0x5468)
#define ACTV_SYM_STEP_CNT_VAL			(0x3FF << 1)
#define ACTV_SYM_STEP_CNT_EN			(0x01 << 0)

#define SST1_VIDEO_DEBUG_HOR_BLANK_AUD_BW_ADJ	(0x546C)
#define HOR_BLANK_AUD_BW_ADJ			(0x01 << 0)

#define SST1_AUDIO_CONTROL			(0x5800)
#define DMA_REQ_GEN_EN				(0x01 << 30)
#define SW_AUD_CODING_TYPE			(0x07 << 27)
#define AUD_DMA_IF_LTNCY_TRG_MODE		(0x01 << 26)
#define AUD_DMA_IF_MODE_CONFIG			(0x01 << 25)
#define AUD_ODD_CHANNEL_DUMMY			(0x01 << 24)
#define AUD_M_VALUE_CMP_SPD_MASTER		(0x07 << 21)
#define DMA_BURST_SEL				(0x07 << 18)
#define AUDIO_BIT_MAPPING_TYPE			(0x03 << 16)
#define PCM_SIZE				(0x03 << 13)
#define AUDIO_CH_STATUS_SAME			(0x01 << 5)
#define AUD_GTC_CHST_EN				(0x01 << 1)

#define SST1_AUDIO_ENABLE			(0x5804)
#define AUDIO_EN				(0x01 << 0)

#define SST1_AUDIO_MASTER_TIMING_GEN		(0x5808)
#define AUDIO_MASTER_TIME_GEN			(0x01 << 0)

#define SST1_AUDIO_DMA_REQUEST_LATENCY_CONFIG	(0x580C)
#define AUD_DMA_ACK_STATUS			(0x01 << 21)
#define AUD_DMA_FORCE_ACK			(0x01 << 20)
#define AUD_DMA_FORCE_ACK_SEL			(0x01 << 19)
#define AUD_DMA_REQ_STATUS			(0x01 << 18)
#define AUD_DMA_FORCE_REQ_VAL			(0x01 << 17)
#define AUD_DMA_FORCE_REQ_SEL			(0x01 << 16)
#define MASTER_DMA_REQ_LTNCY_CONFIG		(0xFF << 0)

#define SST1_AUDIO_MUTE_CONTROL			(0x5810)
#define AUD_MUTE_UNDRUN_EN			(0x01 << 5)
#define AUD_MUTE_OVFLOW_EN			(0x01 << 4)
#define AUD_MUTE_CLKCHG_EN			(0x01 << 1)

#define SST1_AUDIO_MARGIN_CONTROL		(0x5814)
#define FORCE_AUDIO_MARGIN			(0x01 << 16)
#define AUDIO_MARGIN				(0x1FFF << 0)

#define SST1_AUDIO_DATA_WRITE_FIFO		(0x5818)
#define AUDIO_DATA_FIFO				(0xFFFFFFFF << 0)

#define SST1_AUDIO_GTC_CONTROL			(0x5824)
#define AUD_GTC_DELTA				(0xFFFFFFFF << 0)

#define SST1_AUDIO_GTC_VALID_BIT_CONTROL	(0x5828)
#define AUDIO_GTC_VALID_CONTROL			(0x01 << 1)
#define AUDIO_GTC_VALID				(0x01 << 0)

#define SST1_AUDIO_3DLPCM_PACKET_WAIT_TIMER	(0x582C)
#define AUDIO_3D_PKT_WAIT_TIMER			(0x3F << 0)

#define SST1_AUDIO_BIST_CONTROL			(0x5830)
#define SIN_AMPL				(0x0F << 4)
#define AUD_BIST_EN				(0x01 << 0)

#define SST1_AUDIO_BIST_CHANNEL_STATUS_SET0	(0x5834)
#define CHNL_BIT1				(0x03 << 30)
#define CLK_ACCUR				(0x03 << 28)
#define FS_FREQ					(0x0F << 24)
#define CH_NUM					(0x0F << 20)
#define SOURCE_NUM				(0x0F << 16)
#define CAT_CODE				(0xFF << 8)
#define MODE					(0x03 << 6)
#define PCM_MODE				(0x07 << 3)
#define SW_CPRGT				(0x01 << 2)
#define NON_PCM					(0x01 << 1)
#define PROF_APP				(0x01 << 0)

#define SST1_AUDIO_BIST_CHANNEL_STATUS_SET1	(0x5838)
#define CHNL_BIT2				(0x0F << 4)
#define WORD_LENGTH				(0x07 << 1)
#define WORD_MAX				(0x01 << 0)

#define SST1_AUDIO_BUFFER_CONTROL		(0x583C)
#define MASTER_AUDIO_INIT_BUFFER_THRD		(0x7F << 24)
#define MASTER_AUDIO_BUFFER_THRD		(0x3F << 18)
#define MASTER_AUDIO_BUFFER_EMPTY_INT_MASK	(0x01 << 17)
#define MASTER_AUDIO_CHANNEL_COUNT		(0x1F << 12)
#define MASTER_AUDIO_BUFFER_LEVEL		(0x7F << 5)
#define MASTER_AUDIO_BUFFER_LEVEL_BIT_POS	(5)
#define AUD_DMA_NOISE_INT_MASK			(0x01 << 4)
#define AUD_DMA_NOISE_INT			(0x01 << 3)
#define AUD_DMA_NOISE_INT_EN			(0x01 << 2)
#define MASTER_AUDIO_BUFFER_EMPTY_INT		(0x01 << 1)
#define MASTER_AUDIO_BUFFER_EMPTY_INT_EN	(0x01 << 0)

#define SST1_AUDIO_CHANNEL_1_4_REMAP		(0x5840)
#define AUD_CH_04_REMAP				(0x3F << 24)
#define AUD_CH_03_REMAP				(0x3F << 16)
#define AUD_CH_02_REMAP				(0x3F << 8)
#define AUD_CH_01_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_5_8_REMAP		(0x5844)
#define AUD_CH_08_REMAP				(0x3F << 24)
#define AUD_CH_07_REMAP				(0x3F << 16)
#define AUD_CH_06_REMAP				(0x3F << 8)
#define AUD_CH_05_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_9_12_REMAP		(0x5848)
#define AUD_CH_12_REMAP				(0x3F << 24)
#define AUD_CH_11_REMAP				(0x3F << 16)
#define AUD_CH_10_REMAP				(0x3F << 8)
#define AUD_CH_09_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_13_16_REMAP		(0x584C)
#define AUD_CH_16_REMAP				(0x3F << 24)
#define AUD_CH_15_REMAP				(0x3F << 16)
#define AUD_CH_14_REMAP				(0x3F << 8)
#define AUD_CH_13_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_17_20_REMAP		(0x5850)
#define AUD_CH_20_REMAP				(0x3F << 24)
#define AUD_CH_19_REMAP				(0x3F << 16)
#define AUD_CH_18_REMAP				(0x3F << 8)
#define AUD_CH_17_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_21_24_REMAP		(0x5854)
#define AUD_CH_24_REMAP				(0x3F << 24)
#define AUD_CH_23_REMAP				(0x3F << 16)
#define AUD_CH_22_REMAP				(0x3F << 8)
#define AUD_CH_21_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_25_28_REMAP		(0x5858)
#define AUD_CH_28_REMAP				(0x3F << 24)
#define AUD_CH_27_REMAP				(0x3F << 16)
#define AUD_CH_26_REMAP				(0x3F << 8)
#define AUD_CH_25_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_29_32_REMAP		(0x585C)
#define AUD_CH_32_REMAP				(0x3F << 24)
#define AUD_CH_31_REMAP				(0x3F << 16)
#define AUD_CH_30_REMAP				(0x3F << 8)
#define AUD_CH_29_REMAP				(0x3F << 0)

#define SST1_AUDIO_CHANNEL_1_2_STATUS_CTRL_0	(0x5860)
#define MASTER_AUD_GP0_STA_3			(0xFF << 24)
#define MASTER_AUD_GP0_STA_2			(0xFF << 16)
#define MASTER_AUD_GP0_STA_1			(0xFF << 8)
#define MASTER_AUD_GP0_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_1_2_STATUS_CTRL_1	(0x5864)
#define MASTER_AUD_GP0_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_3_4_STATUS_CTRL_0	(0x5868)
#define MASTER_AUD_GP1_STA_3			(0xFF << 24)
#define MASTER_AUD_GP1_STA_2			(0xFF << 16)
#define MASTER_AUD_GP1_STA_1			(0xFF << 8)
#define MASTER_AUD_GP1_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_3_4_STATUS_CTRL_1	(0x586C)
#define MASTER_AUD_GP1_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_5_6_STATUS_CTRL_0	(0x5870)
#define MASTER_AUD_GP2_STA_3			(0xFF << 24)
#define MASTER_AUD_GP2_STA_2			(0xFF << 16)
#define MASTER_AUD_GP2_STA_1			(0xFF << 8)
#define MASTER_AUD_GP2_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_5_6_STATUS_CTRL_1	(0x5874)
#define MASTER_AUD_GP2_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_7_8_STATUS_CTRL_0	(0x5878)
#define MASTER_AUD_GP3_STA_3			(0xFF << 24)
#define MASTER_AUD_GP3_STA_2			(0xFF << 16)
#define MASTER_AUD_GP3_STA_1			(0xFF << 8)
#define MASTER_AUD_GP3_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_7_8_STATUS_CTRL_1	(0x587C)
#define MASTER_AUD_GP3_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_9_10_STATUS_CTRL_0	(0x5880)
#define MASTER_AUD_GP4_STA_3			(0xFF << 24)
#define MASTER_AUD_GP4_STA_2			(0xFF << 16)
#define MASTER_AUD_GP4_STA_1			(0xFF << 8)
#define MASTER_AUD_GP4_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_9_10_STATUS_CTRL_1	(0x5884)
#define MASTER_AUD_GP4_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_11_12_STATUS_CTRL_0	(0x5888)
#define MASTER_AUD_GP5_STA_3			(0xFF << 24)
#define MASTER_AUD_GP5_STA_2			(0xFF << 16)
#define MASTER_AUD_GP5_STA_1			(0xFF << 8)
#define MASTER_AUD_GP5_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_11_12_STATUS_CTRL_1	(0x588C)
#define MASTER_AUD_GP5_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_13_14_STATUS_CTRL_0	(0x5890)
#define MASTER_AUD_GP6_STA_3			(0xFF << 24)
#define MASTER_AUD_GP6_STA_2			(0xFF << 16)
#define MASTER_AUD_GP6_STA_1			(0xFF << 8)
#define MASTER_AUD_GP6_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_13_14_STATUS_CTRL_1	(0x5894)
#define MASTER_AUD_GP6_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_15_16_STATUS_CTRL_0	(0x5898)
#define MASTER_AUD_GP7_STA_3			(0xFF << 24)
#define MASTER_AUD_GP7_STA_2			(0xFF << 16)
#define MASTER_AUD_GP7_STA_1			(0xFF << 8)
#define MASTER_AUD_GP7_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_15_16_STATUS_CTRL_1	(0x589C)
#define MASTER_AUD_GP7_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_17_18_STATUS_CTRL_0	(0x58A0)
#define MASTER_AUD_GP8_STA_3			(0xFF << 24)
#define MASTER_AUD_GP8_STA_2			(0xFF << 16)
#define MASTER_AUD_GP8_STA_1			(0xFF << 8)
#define MASTER_AUD_GP8_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_17_18_STATUS_CTRL_1	(0x58A4)
#define MASTER_AUD_GP8_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_19_20_STATUS_CTRL_0	(0x58A8)
#define MASTER_AUD_GP9_STA_3			(0xFF << 24)
#define MASTER_AUD_GP9_STA_2			(0xFF << 16)
#define MASTER_AUD_GP9_STA_1			(0xFF << 8)
#define MASTER_AUD_GP9_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_19_20_STATUS_CTRL_1	(0x58AC)
#define MASTER_AUD_GP9_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_21_22_STATUS_CTRL_0	(0x58B0)
#define MASTER_AUD_GP10_STA_3			(0xFF << 24)
#define MASTER_AUD_GP10_STA_2			(0xFF << 16)
#define MASTER_AUD_GP10_STA_1			(0xFF << 8)
#define MASTER_AUD_GP10_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_21_22_STATUS_CTRL_1	(0x58B4)
#define MASTER_AUD_GP10_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_23_24_STATUS_CTRL_0	(0x58B8)
#define MASTER_AUD_GP11_STA_3			(0xFF << 24)
#define MASTER_AUD_GP11_STA_2			(0xFF << 16)
#define MASTER_AUD_GP11_STA_1			(0xFF << 8)
#define MASTER_AUD_GP11_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_23_24_STATUS_CTRL_1	(0x58BC)
#define MASTER_AUD_GP11_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_25_26_STATUS_CTRL_0	(0x58C0)
#define MASTER_AUD_GP12_STA_3			(0xFF << 24)
#define MASTER_AUD_GP12_STA_2			(0xFF << 16)
#define MASTER_AUD_GP12_STA_1			(0xFF << 8)
#define MASTER_AUD_GP12_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_25_26_STATUS_CTRL_1	(0x58C4)
#define MASTER_AUD_GP12_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_27_28_STATUS_CTRL_0	(0x58C8)
#define MASTER_AUD_GP13_STA_3			(0xFF << 24)
#define MASTER_AUD_GP13_STA_2			(0xFF << 16)
#define MASTER_AUD_GP13_STA_1			(0xFF << 8)
#define MASTER_AUD_GP13_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_27_28_STATUS_CTRL_1	(0x58CC)
#define MASTER_AUD_GP13_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_29_30_STATUS_CTRL_0	(0x58D0)
#define MASTER_AUD_GP14_STA_3			(0xFF << 24)
#define MASTER_AUD_GP14_STA_2			(0xFF << 16)
#define MASTER_AUD_GP14_STA_1			(0xFF << 8)
#define MASTER_AUD_GP14_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_29_30_STATUS_CTRL_1	(0x58D4)
#define MASTER_AUD_GP14_STA_4			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_31_32_STATUS_CTRL_0	(0x58D8)
#define MASTER_AUD_GP15_STA_3			(0xFF << 24)
#define MASTER_AUD_GP15_STA_2			(0xFF << 16)
#define MASTER_AUD_GP15_STA_1			(0xFF << 8)
#define MASTER_AUD_GP15_STA_0			(0xFF << 0)

#define SST1_AUDIO_CHANNEL_31_32_STATUS_CTRL_1	(0x58DC)
#define MASTER_AUD_GP15_STA_4			(0xFF << 0)

#define SST1_STREAM_IF_CRC_CONTROL_1		(0x58E0)
#define IF_CRC_CLEAR				(0x01 << 13)
#define IF_CRC_PASS				(0x01 << 12)
#define IF_CRC_FAIL				(0x01 << 8)
#define IF_CRC_SW_COMPARE			(0x01 << 4)
#define IF_CRC_EN				(0x01 << 0)

#define SST1_STREAM_IF_CRC_CONTROL_2		(0x58E4)
#define IF_CRC_R_REF				(0xFF << 16)
#define IF_CRC_R_RESULT				(0xFF << 0)

#define SST1_STREAM_IF_CRC_CONTROL_3		(0x58E8)
#define IF_CRC_G_REF				(0xFF << 16)
#define IF_CRC_G_RESULT				(0xFF << 0)

#define SST1_STREAM_IF_CRC_CONTROL_4		(0x58EC)
#define IF_CRC_B_REF				(0xFF << 16)
#define IF_CRC_B_RESULT				(0xFF << 0)

#define SST1_AUDIO_DEBUG_MARGIN_CONTROL		(0x5900)
#define AUDIO_DEBUG_MARGIN_EN			(0x01 << 6)
#define AUDIO_DEBUG_MARGIN_VAL			(0x3F << 0)

#define SST1_SDP_SPLITTING_CONTROL		(0x5C00)
#define SDP_SPLITTING_EN			(0x01 << 0)

#define SST1_INFOFRAME_UPDATE_CONTROL		(0x5C04)
#define HDR_INFO_UPDATE				(0x01 << 4)
#define AUDIO_INFO_UPDATE			(0x01 << 3)
#define AVI_INFO_UPDATE				(0x01 << 2)
#define MPEG_INFO_UPDATE			(0x01 << 1)
#define SPD_INFO_UPDATE				(0x01 << 0)

#define SST1_INFOFRAME_SEND_CONTROL		(0x5C08)
#define HDR_INFO_SEND				(0x01 << 4)
#define AUDIO_INFO_SEND				(0x01 << 3)
#define AVI_INFO_SEND				(0x01 << 2)
#define MPEG_INFO_SEND				(0x01 << 1)
#define SPD_INFO_SEND				(0x01 << 0)

#define SST1_INFOFRAME_SDP_VERSION_CONTROL	(0x5C0C)
#define INFOFRAME_SDP_HB3_SEL			(0x01 << 1)
#define INFOFRAME_SDP_VERSION_SEL		(0x01 << 0)

#define SST1_INFOFRAME_SPD_PACKET_TYPE		(0x5C10)
#define SPD_TYPE				(0xFF << 0)

#define SST1_INFOFRAME_SPD_REUSE_PACKET_CONTROL	(0x5C14)
#define SPD_REUSE_EN				(0x01 << 0)

#define SST1_PPS_SDP_CONTROL			(0x5C20)
#define PPS_SDP_CHANGE_STATUS			(0x01 << 2)
#define PPS_SDP_FRAME_SEND_ENABLE		(0x01 << 1)
#define PPS_SDP_UPDATE				(0x01 << 0)

#define SST1_VSC_SDP_CONTROL_1			(0x5C24)
#define VSC_TOTAL_BYTES_IN_SDP			(0xFFF << 8)
#define VSC_CHANGE_STATUS			(0x01 << 5)
#define VSC_FORCE_PACKET_MARGIN			(0x01 << 4)
#define VSC_FIX_PACKET_SEQUENCE			(0x01 << 3)
#define VSC_EXT_VESA_CEA			(0x01 << 2)
#define VSC_SDP_FRAME_SEND_ENABLE		(0x01 << 1)
#define VSC_SDP_UPDATE				(0x01 << 0)

#define SST1_VSC_SDP_CONTROL_2			(0x5C28)
#define VSC_SETUP_TIME				(0xFFF << 20)
#define VSC_PACKET_MARGIN			(0x1FFF << 0)

#define SST1_MST_WAIT_TIMER_CONTROL_1		(0x5C2C)
#define AUDIO_WAIT_TIMER			(0x1FFF << 16)
#define INFOFRAME_WAIT_TIMER			(0x1FFF << 0)

#define SST1_MST_WAIT_TIMER_CONTROL_2		(0x5C30)
#define PPS_WAIT_TIMER				(0x1FFF << 16)
#define VSC_PACKET_WAIT_TIMER			(0x1FFF << 0)

#define SST1_INFOFRAME_AVI_PACKET_DATA_SET0	(0x5C40)
#define AVI_DB4					(0xFF << 24)
#define AVI_DB3					(0xFF << 16)
#define AVI_DB2					(0xFF << 8)
#define AVI_DB1					(0xFF << 0)

#define SST1_INFOFRAME_AVI_PACKET_DATA_SET1	(0x5C44)
#define AVI_DB8					(0xFF << 24)
#define AVI_DB7					(0xFF << 16)
#define AVI_DB6					(0xFF << 8)
#define AVI_DB5					(0xFF << 0)

#define SST1_INFOFRAME_AVI_PACKET_DATA_SET2	(0x5C48)
#define AVI_DB12				(0xFF << 24)
#define AVI_DB11				(0xFF << 16)
#define AVI_DB10				(0xFF << 8)
#define AVI_DB9					(0xFF << 0)

#define SST1_INFOFRAME_AVI_PACKET_DATA_SET3	(0x5C4C)
#define AVI_DB13				(0xFF << 0)

#define SST1_INFOFRAME_AUDIO_PACKET_DATA_SET0	(0x5C50)
#define AUDIO_DB4				(0xFF << 24)
#define AUDIO_DB3				(0xFF << 16)
#define AUDIO_DB2				(0xFF << 8)
#define AUDIO_DB1				(0xFF << 0)

#define SST1_INFOFRAME_AUDIO_PACKET_DATA_SET1	(0x5C54)
#define AUDIO_DB8				(0xFF << 24)
#define AUDIO_DB7				(0xFF << 16)
#define AUDIO_DB6				(0xFF << 8)
#define AUDIO_DB5				(0xFF << 0)

#define SST1_INFOFRAME_AUDIO_PACKET_DATA_SET2	(0x5C58)
#define AVI_DB10				(0xFF << 8)
#define AVI_DB9					(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET0	(0x5C60)
#define SPD_DB4					(0xFF << 24)
#define SPD_DB3					(0xFF << 16)
#define SPD_DB2					(0xFF << 8)
#define SPD_DB1					(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET1	(0x5C64)
#define SPD_DB8					(0xFF << 24)
#define SPD_DB7					(0xFF << 16)
#define SPD_DB6					(0xFF << 8)
#define SPD_DB5					(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET2	(0x5C68)
#define SPD_DB12				(0xFF << 24)
#define SPD_DB11				(0xFF << 16)
#define SPD_DB10				(0xFF << 8)
#define SPD_DB9					(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET3	(0x5C6C)
#define SPD_DB16				(0xFF << 24)
#define SPD_DB15				(0xFF << 16)
#define SPD_DB14				(0xFF << 8)
#define SPD_DB13				(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET4	(0x5C70)
#define SPD_DB20				(0xFF << 24)
#define SPD_DB19				(0xFF << 16)
#define SPD_DB18				(0xFF << 8)
#define SPD_DB17				(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET5	(0x5C74)
#define SPD_DB24				(0xFF << 24)
#define SPD_DB23				(0xFF << 16)
#define SPD_DB22				(0xFF << 8)
#define SPD_DB21				(0xFF << 0)

#define SST1_INFOFRAME_SPD_PACKET_DATA_SET6	(0x5C78)
#define SPD_DB25				(0xFF << 0)

#define SST1_INFOFRAME_MPEG_PACKET_DATA_SET0	(0x5C80)
#define MPEG_DB4				(0xFF << 24)
#define MPEG_DB3				(0xFF << 16)
#define MPEG_DB2				(0xFF << 8)
#define MPEG_DB1				(0xFF << 0)

#define SST1_INFOFRAME_MPEG_PACKET_DATA_SET1	(0x5C84)
#define MPEG_DB8				(0xFF << 24)
#define MPEG_DB7				(0xFF << 16)
#define MPEG_DB6				(0xFF << 8)
#define MPEG_DB5				(0xFF << 0)

#define SST1_INFOFRAME_MPEG_PACKET_DATA_SET2	(0x5C88)
#define MPEG_DB10				(0xFF << 8)
#define MPEG_DB9				(0xFF << 0)

#define SST1_INFOFRAME_SPD_REUSE_PACKET_HEADER_SET	(0x5C90)
#define SPD_REUSE_HB3				(0xFF << 24)
#define SPD_REUSE_HB2				(0xFF << 16)
#define SPD_REUSE_HB1				(0xFF << 8)
#define SPD_REUSE_HB0				(0xFF << 0)

#define SST1_INFOFRAME_SPD_REUSE_PACKET_PARITY_SET	(0x5C94)
#define SPD_REUSE_PB3				(0xFF << 24)
#define SPD_REUSE_PB2				(0xFF << 16)
#define SPD_REUSE_PB1				(0xFF << 8)
#define SPD_REUSE_PB0				(0xFF << 0)

#define SST1_HDR_PACKET_DATA_SET_0		(0x5CA0)
#define HDR_INFOFRAME_DATA_0			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_1		(0x5CA4)
#define HDR_INFOFRAME_DATA_1			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_2		(0x5CA8)
#define HDR_INFOFRAME_DATA_2			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_3		(0x5CAC)
#define HDR_INFOFRAME_DATA_3			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_4		(0x5CB0)
#define HDR_INFOFRAME_DATA_4			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_5		(0x5CB4)
#define HDR_INFOFRAME_DATA_5			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_6		(0x5CB8)
#define HDR_INFOFRAME_DATA_6			(0xFFFFFFFF << 0)

#define SST1_HDR_PACKET_DATA_SET_7		(0x5CBC)
#define HDR_INFOFRAME_DATA_7			(0xFFFFFFFF << 0)

/* PPS03[31:24], PPS02[23:16], PPS01[15:8], PPS00[7:0] */
#define PPS0xN(val)				(val)
#define PPS1xN(val)				(val << 8)
#define PPS2xN(val)				(val << 16)
#define PPS3xN(val)				(val << 24)

#define SST1_PPS_SDP_PAYLOAD_0			(0x5D00)
#define PPS_SDP_DATA_0				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_1			(0x5D04)
#define PPS_SDP_DATA_1				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_2			(0x5D08)
#define PPS_SDP_DATA_2				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_3			(0x5D0C)
#define PPS_SDP_DATA_3				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_4			(0x5D10)
#define PPS_SDP_DATA_4				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_5			(0x5D14)
#define PPS_SDP_DATA_5				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_6			(0x5D18)
#define PPS_SDP_DATA_6				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_7			(0x5D1C)
#define PPS_SDP_DATA_7				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_8			(0x5D20)
#define PPS_SDP_DATA_8				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_9			(0x5D24)
#define PPS_SDP_DATA_9				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_10			(0x5D28)
#define PPS_SDP_DATA_10				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_11			(0x5D2C)
#define PPS_SDP_DATA_11				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_12			(0x5D30)
#define PPS_SDP_DATA_12				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_13			(0x5D34)
#define PPS_SDP_DATA_13				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_14			(0x5D38)
#define PPS_SDP_DATA_14				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_15			(0x5D3C)
#define PPS_SDP_DATA_15				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_16			(0x5D40)
#define PPS_SDP_DATA_16				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_17			(0x5D44)
#define PPS_SDP_DATA_17				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_18			(0x5D48)
#define PPS_SDP_DATA_18				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_19			(0x5D4C)
#define PPS_SDP_DATA_19				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_20			(0x5D50)
#define PPS_SDP_DATA_20				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_21			(0x5D54)
#define PPS_SDP_DATA_21				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_22			(0x5D58)
#define PPS_SDP_DATA_22				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_23			(0x5D5C)
#define PPS_SDP_DATA_23				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_24			(0x5D60)
#define PPS_SDP_DATA_24				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_25			(0x5D64)
#define PPS_SDP_DATA_25				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_26			(0x5D68)
#define PPS_SDP_DATA_26				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_27			(0x5D6C)
#define PPS_SDP_DATA_27				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_28			(0x5D70)
#define PPS_SDP_DATA_28				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_29			(0x5D74)
#define PPS_SDP_DATA_29				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_30			(0x5D78)
#define PPS_SDP_DATA_30				(0xFFFFFFFF << 0)

#define SST1_PPS_SDP_PAYLOAD_31			(0x5D7C)
#define PPS_SDP_DATA_31				(0xFFFFFFFF << 0)

#define SST1_VSC_SDP_DATA_PAYLOAD_FIFO		(0x5D80)
#define VSC_SDP_DATA_PAYLOAD_FIFO		(0xFFFFFFFF << 0)

/* PHY register */
#define DEFAULT_SFR_CNT				54

#define CMN_REG0009				(0x0024)
#define ANA_AUX_TX_LVL_CTRL			(0x0F << 3)
#define ANA_AUX_TX_LVL_CTRL_VAL(_v_)		((_v_) << 3)

#define CMN_REG00A2				(0x0288)
#define LANE_MUX_SEL_DP_LN3			(0x01 << 7)
#define LANE_MUX_SEL_DP_LN2			(0x01 << 6)
#define LANE_MUX_SEL_DP_LN1			(0x01 << 5)
#define LANE_MUX_SEL_DP_LN0			(0x01 << 4)
#define DP_LANE_EN_LN3				(0x01 << 3)
#define DP_LANE_EN_LN2				(0x01 << 2)
#define DP_LANE_EN_LN1				(0x01 << 1)
#define DP_LANE_EN_LN0				(0x01 << 0)

#define CMN_REG00A3				(0x028C)
#define DP_TX_LINK_BW				(0x03 << 5)
#define DP_TX_LINK_BW_VAL(_v_)			((_v_) << 5)
#define OVRD_RX_CDR_DATA_MODE_EXIT		(0x01 << 4)

#define CMN_REG00B4				(0x02D0)
#define ROPLL_SSC_EN				(0x01 << 1)

#define CMN_REG00E3				(0x038C)
#define DP_INIT_RSTN				(0x01 << 3)
#define DP_CMN_RSTN				(0x01 << 2)
#define DP_CMN_RSTN_VAL(_v_)			((_v_) << 2)
#define CDR_WATCHDOG_EN				(0x01 << 1)

#define TRSV_REG0204				(0x0810)
#define LN0_TX_DRV_LVL_CTRL			(0x1F << 0)

#define TRSV_REG0215				(0x0854)
#define LN0_ANA_TX_SER_TXCLK_INV	(0x01 << 1)

#define TRSV_REG0400				(0x1000)
#define OVRD_LN1_TX_DRV_BECON_LFPS_OUT_EN	(0x01 << 5)

#define TRSV_REG0404				(0x1010)
#define LN1_TX_DRV_LVL_CTRL			(0x1F << 0)

#define TRSV_REG0415				(0x1054)
#define LN1_ANA_TX_SER_TXCLK_INV	(0x01 << 1)

#define TRSV_REG0604				(0x1810)
#define LN2_TX_DRV_LVL_CTRL			(0x1F << 0)

#define TRSV_REG0615				(0x1854)
#define LN2_ANA_TX_SER_TXCLK_INV	(0x01 << 1)

#define TRSV_REG0800				(0x2000)
#define OVRD_LN3_TX_DRV_BECON_LFPS_OUT_EN	(0x01 << 5)

#define TRSV_REG0804				(0x2010)
#define LN3_TX_DRV_LVL_CTRL			(0x1F << 0)

#define TRSV_REG0815				(0x2054)
#define LN3_ANA_TX_SER_TXCLK_INV	(0x01 << 1)

#define MAX_SLICE_COUNT 4
#define SST_REG(reg) (reg + (0x1000 * sst_id))

DEFINE_CAL_REGS_FUNCS(dp_link, MAX_DP_CNT);
DEFINE_CAL_REGS_FUNCS(dp_phy, MAX_DP_CNT);

const u32 phy_default_value[DEFAULT_SFR_CNT][2] = {
	{ 0x0830, 0x07 }, { 0x085C, 0x80 }, { 0x1030, 0x07 }, { 0x105C, 0x80 },
	{ 0x1830, 0x07 }, { 0x185C, 0x80 }, { 0x2030, 0x07 }, { 0x205C, 0x80 },
	{ 0x0228, 0x38 }, { 0x0104, 0x44 }, { 0x0248, 0x44 }, { 0x038C, 0x02 },
	{ 0x0878, 0x04 }, { 0x1878, 0x04 }, { 0x0898, 0x77 }, { 0x1898, 0x77 },
	{ 0x0054, 0x01 }, { 0x00E0, 0x38 }, { 0x0060, 0x24 }, { 0x0064, 0x77 },
	{ 0x0070, 0x76 }, { 0x0234, 0xE8 }, { 0x0AF4, 0x15 }, { 0x1AF4, 0x15 },
	{ 0x081C, 0xE5 }, { 0x181C, 0xE5 }, { 0x091C, 0x1F }, { 0x191C, 0x1F },
	{ 0x0928, 0x7C }, { 0x1928, 0x7C }, { 0x0994, 0x14 }, { 0x1994, 0x14 },
	{ 0x099C, 0x48 }, { 0x199C, 0x48 }, { 0x09A4, 0x0B }, { 0x09A8, 0x62 },
	{ 0x19A4, 0x0B }, { 0x19A8, 0x62 }, { 0x09B8, 0x3E }, { 0x19B8, 0x3E },
	{ 0x09E4, 0x05 }, { 0x09E8, 0x02 }, { 0x09EC, 0x02 }, { 0x19E4, 0x05 },
	{ 0x19E8, 0x02 }, { 0x19EC, 0x02 }, { 0x0A34, 0x1C }, { 0x1A34, 0x1C },
	{ 0x0A98, 0x2F }, { 0x1A98, 0x2F }, { 0x0C30, 0x0C }, { 0x0C48, 0x08 },
	{ 0x1C30, 0x0C }, { 0x1C48, 0x08 },
};

const u32 phy_tune_parameters[4][4][4] = {
	/* {amp, post, pre, idrv} */
	{
		/* Swing Level_0 */
		{ 0x21, 0x10, 0x42, 0xE5 }, /* Pre-emphasis Level_0 */
		{ 0x25, 0x14, 0x42, 0xE5 }, /* Pre-emphasis Level_1 */
		{ 0x26, 0x17, 0x43, 0xE5 }, /* Pre-emphasis Level_2 */
		{ 0x2B, 0x1C, 0x43, 0xE7 }, /* Pre-emphasis Level_3 */
	},
	{
		/* Swing Level_1 */
		{ 0x26, 0x10, 0x42, 0xE7 }, /* Pre-emphasis Level_0 */
		{ 0x2B, 0x15, 0x42, 0xE7 }, /* Pre-emphasis Level_1 */
		{ 0x2B, 0x18, 0x43, 0xE7 }, /* Pre-emphasis Level_2 */
		{ 0x2B, 0x18, 0x43, 0xE7 }, /* Pre-emphasis Level_3 */
	},
	{
		/* Swing Level_2 */
		{ 0x2A, 0x10, 0x42, 0xE7 }, /* Pre-emphasis Level_0 */
		{ 0x2B, 0x15, 0x43, 0xE7 }, /* Pre-emphasis Level_1 */
		{ 0x2B, 0x15, 0x43, 0xE7 }, /* Pre-emphasis Level_2 */
		{ 0x2B, 0x15, 0x43, 0xE7 }, /* Pre-emphasis Level_3 */
	},
	{
		/* Swing Level_3 */
		{ 0x2B, 0x10, 0x43, 0xE7 }, /* Pre-emphasis Level_0 */
		{ 0x2B, 0x10, 0x43, 0xE7 }, /* Pre-emphasis Level_1 */
		{ 0x2B, 0x10, 0x43, 0xE7 }, /* Pre-emphasis Level_2 */
		{ 0x2B, 0x10, 0x43, 0xE7 }, /* Pre-emphasis Level_3 */
	},
};

const struct dp_support_video support_videos[] = {
	/*               width,     hsync,    height,   vsync, vbackporch,
	 *                   hfrontporch,hbackporch, vfrontporch, pixel_clk, v_sync_pol,    h_sync_pol,    vic, name
	 */
	{ V640X480P60, 640, 16, 96, 48, 480, 10, 2, 33, 25200000, SYNC_NEGATIVE,
	  SYNC_NEGATIVE, 1, "V640X480P60" },
	{ V640X480P30, 640, 16, 96, 48, 480, 10, 2, 33, 12600000, SYNC_NEGATIVE,
	  SYNC_NEGATIVE, 1, "V640X480P30" },
	{ V720X480P60, 720, 16, 62, 60, 480, 9, 6, 30, 27027000, SYNC_NEGATIVE,
	  SYNC_NEGATIVE, 2, "V720X480P60" },
	{ V720X576P50, 720, 12, 64, 68, 576, 5, 5, 39, 27000000, SYNC_NEGATIVE,
	  SYNC_NEGATIVE, 17, "V720X576P50" },
	{ V1280X800P60RB, 1280, 48, 32, 80, 800, 3, 6, 14, 71000000,
	  SYNC_NEGATIVE, SYNC_POSITIVE, 0, "V1280X800P60RB" },
	{ V1280X720P60, 1280, 110, 40, 220, 720, 5, 5, 20, 74250000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 4, "V1280X720P60" },
	{ V1366X768P60, 1366, 70, 143, 213, 768, 3, 3, 24, 85500000,
	  SYNC_POSITIVE, SYNC_NEGATIVE, 0, "V1366X768P60" },
	{ V1280X1024P60, 1280, 48, 112, 248, 1024, 1, 3, 38, 108000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 0, "V1280X1024P60" },
	{ V1920X1080P24, 1920, 638, 44, 148, 1080, 4, 5, 36, 74250000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 32, "V1920X1080P24" },
	{ V1920X1080P25, 1920, 528, 44, 148, 1080, 4, 5, 36, 74250000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 33, "V1920X1080P25" },
	{ V1920X1080P30, 1920, 88, 44, 148, 1080, 4, 5, 36, 74250000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 34, "V1920X1080P30" },
	{ V1600X900P60RB, 1600, 24, 80, 96, 900, 1, 3, 96, 108000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 0, "V1600X900P60RB" },
	{ V1920X1080P60, 1920, 88, 44, 148, 1080, 4, 5, 36, 148500000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 16, "V1920X1080P60" },
	{ V1920X1200P60, 1920, 48, 32, 80, 1200, 3, 6, 26, 154000000,
	  SYNC_NEGATIVE, SYNC_POSITIVE, 16, "V1920X1200P60" },
	{ V1920X1200P60P, 1920, 48, 32, 80, 1200, 3, 6, 26, 154128000,
	  SYNC_NEGATIVE, SYNC_POSITIVE, 16, "V1920X1200P60P" },
	{ V1920X1200P30, 1920, 48, 32, 80, 1200, 3, 6, 26, 77000000,
	  SYNC_NEGATIVE, SYNC_POSITIVE, 16, "V1920X1200P30" },
	{ V1920X1200P30P, 1920, 48, 32, 80, 1200, 3, 6, 26, 77064000,
	  SYNC_NEGATIVE, SYNC_POSITIVE, 16, "V1920X1200P30P" },
	{ V3840X2160P24, 3840, 1276, 88, 296, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 93, "V3840X2160P24" },
	{ V3840X2160P25, 3840, 1056, 88, 296, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 94, "V3840X2160P25" },
	{ V3840X2160P30, 3840, 176, 88, 296, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 95, "V3840X2160P30" },
	{ V4096X2160P24, 4096, 1020, 88, 296, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 98, "V4096X2160P24" },
	{ V4096X2160P25, 4096, 968, 88, 128, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 99, "V4096X2160P25" },
	{ V4096X2160P30, 4096, 88, 88, 128, 2160, 8, 10, 72, 297000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 100, "V4096X2160P30" },
	{ V3840X2160P50, 3840, 1056, 88, 296, 2160, 8, 10, 72, 594000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 96, "V3840X2160P50" },
	{ V3840X2160P60, 3840, 176, 88, 296, 2160, 8, 10, 72, 594000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 97, "V3840X2160P60" },
	{ V4096X2160P50, 4096, 968, 88, 128, 2160, 8, 10, 72, 594000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 101, "V4096X2160P50" },
	{ V4096X2160P60, 4096, 88, 88, 128, 2160, 8, 10, 72, 594000000,
	  SYNC_POSITIVE, SYNC_POSITIVE, 102, "V4096X2160P60" },
	/* Used for ICAS */
	{ V1560X700P60, 1560, 30, 40, 70, 700, 9, 2, 20, 74562000,
	  SYNC_NEGATIVE, SYNC_NEGATIVE, 20, "V1560X700P60" },
	{ V800X400P60, 800, 112, 128, 136, 400, 10, 10, 25, 31399200,
	  SYNC_NEGATIVE, SYNC_NEGATIVE, 20, "V800X400P60" },
	{ V1120X780P60, 1120, 125, 1, 16, 780, 77, 1, 10, 65600000,
	  SYNC_NEGATIVE, SYNC_NEGATIVE, 20, "V1120X780P60" },
	/* Used for AR HUD */
	{ V1440X720P60, 1440, 32, 8, 32, 720, 16, 22, 2, 66000000,
	  SYNC_POSITIVE, SYNC_NEGATIVE, 20, "V1440X720P60" },
	{ V1440X2560P60, 1440, 96, 64, 160, 2560, 27, 24, 6, 276300000,
	  SYNC_POSITIVE, SYNC_NEGATIVE, 20, "V1440X2560P60" },
	{ V1800X900P60, 1800, 166, 101, 67, 900, 12, 10, 10, 119400000,
	  SYNC_POSITIVE, SYNC_NEGATIVE, 20, "V1800X900P60" },
};

int dp_regs_desc_init(u32 dp_id, struct dp_regs *regs)
{
	cal_regs_desc_check(dp_id, MAX_DP_CNT, __func__);

	cal_regs_desc_save(dp_link, regs->link_addr, __func__, REGS_DP, dp_id);
	cal_regs_desc_save(dp_phy, regs->phy_addr, __func__, REGS_DPPHY, dp_id);

	return 0;
}
void dp_reg_sw_reset(u32 id)
{
	u32 cnt = 200;
	u32 state;

	dp_link_write_mask(id, SYSTEM_SW_RESET_CONTROL, ~0, SW_RESET);
	udelay(1);
	/* the bit does not self-clear; the CPU has to release it */
	dp_link_write_mask(id, SYSTEM_SW_RESET_CONTROL, 0, SW_RESET);

	do {
		state = dp_link_read(id, SYSTEM_SW_RESET_CONTROL) & SW_RESET;
		cnt--;
		udelay(10);
	} while (state && cnt);

	if (!cnt)
		cal_log_err(id, "%s is timeout.\n", __func__);
}

static void dp_reg_set_oscclk_qch_func_en(u32 id, u32 en)
{
	dp_link_write_mask(id, SYSTEM_OSCLK_QCH_FUNCTION_ENABLE, en ? ~0 : 0,
			   OSCCLK_QCH_FUNC_EN);
}

static void dp_reg_set_osc_clk_div(u32 id, u32 mhz)
{
	dp_link_write_mask(id, OSC_CLK_DIV_HPD, HPD_EVENT_CLK_COUNT_VAL(mhz),
			   HPD_EVENT_CLK_COUNT);
	dp_link_write_mask(id, OSC_CLK_DIV_HDCP_10US,
			   I2C_GEN10US_TIMER_VAL(mhz), I2C_GEN10US_TIMER);
	dp_link_write_mask(id, OSC_CLK_DIV_GTC_1MS,
			   GTC_1MS_OSC_CLK_COUNT_VAL(mhz), GTC_1MS_OSC_CLK_COUNT);
	dp_link_write_mask(id, OSC_CLK_DIV_AUX_1US,
			   AUX_1US_OSC_CLK_COUNT_VAL(mhz), AUX_1US_OSC_CLK_COUNT);
	dp_link_write_mask(id, OSC_CLK_DIV_AUX_MAN_UI,
			   AUX_MAN_UI_OSC_CLK_COUNT_VAL(mhz),
			   AUX_MAN_UI_OSC_CLK_COUNT);
	dp_link_write_mask(id, OSC_CLK_DIV_AUX_10US,
			   AUX_10US_OSC_CLK_COUNT_VAL(mhz),
			   AUX_10US_OSC_CLK_COUNT);
}
void dp_reg_phy_reset(u32 id, u32 en)
{
	if (en)
		dp_phy_write_mask(id, CMN_REG00E3, DP_CMN_RSTN_VAL(0),
				  DP_CMN_RSTN);
	else {
		dp_phy_write(id, CMN_REG00E3, DP_INIT_RSTN | CDR_WATCHDOG_EN);

		udelay(1);

		dp_phy_write(id, CMN_REG00E3,
			     DP_INIT_RSTN | DP_CMN_RSTN | CDR_WATCHDOG_EN);
	}
}

void dp_reg_phy_init_setting(u32 id)
{
	int i;

	for (i = 0; i < DEFAULT_SFR_CNT; i++)
		dp_phy_write(id, phy_default_value[i][0],
			     phy_default_value[i][1]);

	dp_phy_write_mask(id, CMN_REG0009, DP_CMN_RSTN_VAL(0xD),
			  ANA_AUX_TX_LVL_CTRL);
}

/*
 * The trained link rate, as last handed to dp_reg_phy_set_link_bw().
 *
 * It cannot be read back from the PHY here: CMN_REG00A3 is a Samsung DP PHY
 * register, and this SoC pairs the link with a Synopsys combo PHY whose block
 * is deliberately not mapped, so the read returns 0 and decodes as 1.62Gbps.
 * That fed dp_reg_get_ls_clk() a link rate 1.667x too low, so NVID went to the
 * sink as 162000 for a link actually running at 2.7Gbps and the recovered
 * pixel clock was nonsense -- a trained link, symbols flowing, and a black
 * screen.
 */
static u8 dp_link_bw[MAX_DP_CNT] = { LINK_RATE_2_7Gbps, LINK_RATE_2_7Gbps };

u32 dp_reg_phy_get_link_bw(u32 id)
{
	return dp_link_bw[id];
}

void dp_reg_phy_set_link_bw(u32 id, u8 link_rate)
{
	u32 val = 0;

	dp_link_bw[id] = link_rate;

	switch (link_rate) {
	case LINK_RATE_8_1Gbps:
		val = 0x03;
		break;
	case LINK_RATE_5_4Gbps:
		val = 0x02;
		break;
	case LINK_RATE_2_7Gbps:
		val = 0x01;
		break;
	case LINK_RATE_1_62Gbps:
		val = 0x00;
		break;
	default:
		val = 0x02;
	}

	dp_phy_write_mask(id, CMN_REG00A3, DP_TX_LINK_BW_VAL(val),
			  DP_TX_LINK_BW);
}

void dp_reg_phy_mode_setting(u32 id)
{
	u32 lane_config_val = 0;
	u32 lane_en_val = 0;

	lane_config_val = LANE_MUX_SEL_DP_LN3 | LANE_MUX_SEL_DP_LN2 |
			  LANE_MUX_SEL_DP_LN1 | LANE_MUX_SEL_DP_LN0;
	lane_en_val = DP_LANE_EN_LN3 | DP_LANE_EN_LN2 | DP_LANE_EN_LN1 |
		      DP_LANE_EN_LN0;

	if (dp_reg_phy_get_link_bw(id) < LINK_RATE_5_4Gbps) {
		dp_phy_write_mask(id, TRSV_REG0215, ~0,
				  LN0_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0415, ~0,
				  LN1_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0615, ~0,
				  LN2_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0815, ~0,
				  LN3_ANA_TX_SER_TXCLK_INV);
	} else {
		dp_phy_write_mask(id, TRSV_REG0215, 0,
				  LN0_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0415, 0,
				  LN1_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0615, 0,
				  LN2_ANA_TX_SER_TXCLK_INV);
		dp_phy_write_mask(id, TRSV_REG0815, 0,
				  LN3_ANA_TX_SER_TXCLK_INV);
	}

	dp_phy_write(id, CMN_REG00A2, lane_config_val | lane_en_val);
}

static void dp_reg_phy_ssc_enable(u32 id, u32 en)
{
	u32 val;

	val = en ? ~0 : 0;
	dp_phy_write_mask(id, CMN_REG00B4, val, ROPLL_SSC_EN);
}

void dp_reg_wait_phy_pll_lock(u32 id)
{
	u32 cnt = 165; /* wait for 150us + 10% margin */
	u32 state;

	do {
		state = dp_link_read(id, SYSTEM_PLL_LOCK_CONTROL) &
			PLL_LOCK_STATUS;
		cnt--;
		udelay(1);
	} while (!state && cnt);

	if (!cnt)
		cal_log_err(id, "%s is timeout.\n", __func__);
}

void dp_reg_set_lane_count(u32 id, u8 lane_cnt)
{
	dp_link_write(id, SYSTEM_MAIN_LINK_LANE_COUNT, lane_cnt);
}

u32 dp_reg_get_lane_count(u32 id)
{
	return dp_link_read(id, SYSTEM_MAIN_LINK_LANE_COUNT);
}

void dp_reg_set_enhanced_mode(u32 id, u32 en)
{
	int i = 0;
	u32 val;

	val = en ? ~0 : 0;

	for (i = 0; i < MAX_SST_CNT; i++)
		dp_link_write_mask(id, SST1_MAIN_CONTROL + 0x1000 * i, val,
				   ENHANCED_MODE);
}

void dp_reg_set_training_pattern(u32 id, dp_training_pattern pattern)
{
	dp_link_write_mask(id, PCS_TEST_PATTERN_CONTROL, 0,
			   LINK_QUALITY_PATTERN_SET);
	dp_link_write_mask(id, PCS_CONTROL,
			   LINK_TRAINING_PATTERN_SET_VAL(pattern),
			   LINK_TRAINING_PATTERN_SET);

	dp_link_write_mask(id, PCS_CONTROL, ~0, BIT_SWAP);

	/* TPS1-3 must not be scrambled; real data and TPS4 must be. */
	dp_reg_scrambling_enable(id, pattern == NORAMAL_DATA ||
				     pattern == TRAINING_PATTERN_4);
}

void dp_reg_scrambling_enable(u32 id, bool enable)
{
	dp_link_write_mask(id, PCS_CONTROL, !enable, SCRAMBLE_BYPASS);
}

void dp_reg_set_phy_tune(u32 id, u32 phy_lane_num, u32 amp_lvl, u32 pre_emp_lvl)
{
	u32 addr = 0;
	u32 val = 0;
	int i;

	switch (phy_lane_num) {
	case 0:
		addr = TRSV_REG0204;
		break;
	case 1:
		addr = TRSV_REG0404;
		break;
	case 2:
		addr = TRSV_REG0604;
		break;
	case 3:
		addr = TRSV_REG0804;
		break;
	default:
		addr = TRSV_REG0204;
		break;
	}

	for (i = AMP; i <= IDRV; i++) {
		val = phy_tune_parameters[amp_lvl][pre_emp_lvl][i];
		dp_phy_write(id, addr + i * 4, val);
	}
}

static void dp_reg_set_phy_voltage_and_pre_emphasis(u32 id, u8 *voltage,
						    u8 *pre_emphasis)
{
	dp_reg_set_phy_tune(id, 0, voltage[0], pre_emphasis[0]);
	dp_reg_set_phy_tune(id, 1, voltage[1], pre_emphasis[1]);
	dp_reg_set_phy_tune(id, 2, voltage[2], pre_emphasis[2]);
	dp_reg_set_phy_tune(id, 3, voltage[3], pre_emphasis[3]);
}

void dp_reg_set_voltage_and_pre_emphasis(u32 id, u8 *voltage, u8 *pre_emphasis)
{
	dp_reg_set_phy_voltage_and_pre_emphasis(id, voltage, pre_emphasis);
}

static void dp_reg_common_function_enable(u32 id, u32 en)
{
	u32 val;

	val = en ? ~0 : 0;

	dp_link_write_mask(id, SYSTEM_COMMON_FUNCTION_ENABLE, val, PCS_FUNC_EN);
	dp_link_write_mask(id, SYSTEM_COMMON_FUNCTION_ENABLE, val, AUX_FUNC_EN);
}

static void dp_reg_sst_function_enable(u32 id, u32 sst_id, u32 en)
{
	u32 reg_offset = 0;

	switch (sst_id) {
	case 0:
		reg_offset = SYSTEM_SST1_FUNCTION_ENABLE;
		break;
	case 1:
		reg_offset = SYSTEM_SST2_FUNCTION_ENABLE;
		break;
	case 2:
		reg_offset = SYSTEM_SST3_FUNCTION_ENABLE;
		break;
	case 3:
		reg_offset = SYSTEM_SST4_FUNCTION_ENABLE;
		break;
	default:
		reg_offset = SYSTEM_SST1_FUNCTION_ENABLE;
	}

	dp_link_write_mask(id, reg_offset, en, SST1_VIDEO_FUNC_EN);
}

static void dp_reg_set_sst_stream_enable(u32 id, u32 sst_id, u32 en)
{
	dp_link_write_mask(id, MST_STREAM_1_ENABLE + 0x10 * sst_id, en,
			   STRM_1_EN);
}

static void
dp_reg_set_common_interrupt_mask(u32 id, enum dp_interrupt_mask param, u8 set)
{
	u32 val = set ? ~0 : 0;

	switch (param) {
	case HOTPLUG_CHG_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HPD_CHG_MASK);
		break;
	case HPD_LOST_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HPD_LOST_MASK);
		break;
	case PLUG_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HPD_PLUG_MASK);
		break;
	case HPD_IRQ_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HPD_IRQ_MASK);
		break;
	case RPLY_RECEIV_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   AUX_REPLY_RECEIVED_MASK);
		break;
	case AUX_ERR_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   AUX_ERR_MASK);
		break;
	case HDCP_LINK_CHECK_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HDCP_R0_CHECK_FLAG_MASK);
		break;
	case HDCP_LINK_FAIL_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HDCP_LINK_CHK_FAIL_MASK);
		break;
	case HDCP_R0_READY_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   HDCP_R0_CHECK_FLAG_MASK);
		break;
	case PLL_LOCK_CHG_INT_MASK:
		dp_link_write_mask(id, SYSTEM_IRQ_COMMON_STATUS_MASK, val,
				   PLL_LOCK_CHG_MASK);
		break;
	case ALL_INT_MASK:
		dp_link_write(id, SYSTEM_IRQ_COMMON_STATUS_MASK, 0xFF);
		break;
	default:
		break;
	}
}

static void dp_reg_set_sst_interrupt_mask(u32 id, u32 sst_id,
					  enum dp_interrupt_mask param, u8 set)
{
	u32 val = set ? ~0 : 0;

	switch (param) {
	case VIDEO_FIFO_UNDER_FLOW_MASK:
		dp_link_write_mask(id,
				   SST1_INTERRUPT_MASK_SET0 + 0x1000 * sst_id,
				   val, MAPI_FIFO_UNDER_FLOW_MASK);
		break;
	case VSYNC_DET_INT_MASK:
		dp_link_write_mask(id,
				   SST1_INTERRUPT_MASK_SET0 + 0x1000 * sst_id,
				   val, VSYNC_DET_MASK);
		break;
	case ALL_INT_MASK:
		dp_link_write(id, SST1_INTERRUPT_MASK_SET0 + 0x1000 * sst_id,
			      0xFF);
		dp_link_write(id, SST1_INTERRUPT_STATUS_SET1 + 0x1000 * sst_id,
			      0xFF);
		break;
	default:
		break;
	}
}

void dp_reg_set_hpd_interrupt(u32 id, u32 en)
{
	u32 val = en ? ~0 : 0;

	dp_link_write(id, SYSTEM_IRQ_COMMON_STATUS, ~0);
	/*
	 * TODO : Check the PLUG_IN Interrupt of DP_LINK
	 * The role of PLUG_IN is by HPD_GPIO.
	 * So, Enabling DP's PLUG_IN IRQ is redundant.
	 * The Problem occurred because the PLUG_IN IRQ of DP_LINK
	 * was working in the reset sequence when boot.
	 * (The DP suspend and Link_training are overlapped.)
	 */

	dp_reg_set_common_interrupt_mask(id, HPD_IRQ_INT_MASK, val);
	/* dp_reg_set_common_interrupt_mask(id, HOTPLUG_CHG_INT_MASK, val); */
	dp_reg_set_common_interrupt_mask(id, HPD_LOST_INT_MASK, val);
	/* dp_reg_set_common_interrupt_mask(id, PLUG_INT_MASK, val); */
}

void dp_reg_set_plug_interrupt(u32 id, u32 en)
{
	u32 val = en ? ~0 : 0;

	dp_link_write(id, SYSTEM_IRQ_COMMON_STATUS, ~0);
	/*
	 * TODO : Check the PLUG_IN Interrupt of DP_LINK
	 * DP plug_in/Out is abnormal work after S2R without this code.
	 */

	dp_reg_set_common_interrupt_mask(id, HPD_IRQ_INT_MASK, val);
	dp_reg_set_common_interrupt_mask(id, HOTPLUG_CHG_INT_MASK, val);
	dp_reg_set_common_interrupt_mask(id, HPD_LOST_INT_MASK, val);
	dp_reg_set_common_interrupt_mask(id, PLUG_INT_MASK, val);
}

#define FIN_MHZ 24
#define DEGLITCH_UDELAY 10

/*
 * There is no HPD wire on a USB-C connector: the sink's HPD arrives over VDMs
 * and reaches us as a bridge notification. Drive the link's HPD input from
 * that instead, which is what HPD_FORCE and host-controlled events are for.
 * Without this SYSTEM_HPD_CONTROL.HPD_STATUS never asserts and every path
 * that gates on it decides nothing is plugged in.
 */
static void dp_reg_set_hpd_force(u32 id, bool plugged)
{
	u32 val = HPD_FORCE_EN | HPD_EVENT_CTRL_EN | (plugged ? HPD_FORCE : 0);
	u32 mask = HPD_FORCE_EN | HPD_EVENT_CTRL_EN | HPD_FORCE;

	dp_link_write_mask(id, SYSTEM_HPD_CONTROL, val, mask);
}

u32 dp_reg_get_hpd_status(u32 id)
{
	u32 val, cnt = 2; /* minimum retry count of double */

	/* try to wait until HPD_DEGLITCH_COUNT which is counted at 24 MHz */
	val = dp_link_read_mask(id, SYSTEM_HPD_CONTROL, HPD_DEGLITCH_COUNT) >>
	      16;
	cnt *= (val / (FIN_MHZ * DEGLITCH_UDELAY));

	do {
		val = dp_link_read_mask(id, SYSTEM_HPD_CONTROL, HPD_STATUS);
		if (val)
			break;

		udelay(DEGLITCH_UDELAY);
		cnt--;
	} while (!val && cnt);

	if (!cnt && !val)
		cal_log_err(id, "HPD_STATUS waiting timeout(%#x)\n",
			    dp_link_read(id, SYSTEM_HPD_CONTROL));

	return val;
}

u32 dp_reg_get_int_and_clear(u32 id, dp_irq_reg_type_t irq_reg)
{
	u32 val = 0;
	u32 irq_status_reg = 0;

	switch (irq_reg) {
	case DP_IRQ_REG_SST1_SET0:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET0;
		break;
	case DP_IRQ_REG_SST2_SET0:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET0 + 0x1000;
		break;
	case DP_IRQ_REG_SST3_SET0:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET0 + 0x2000;
		break;
	case DP_IRQ_REG_SST4_SET0:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET0 + 0x3000;
		break;
	case DP_IRQ_REG_SST1_SET1:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET1;
		break;
	case DP_IRQ_REG_SST2_SET1:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET1 + 0x1000;
		break;
	case DP_IRQ_REG_SST3_SET1:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET1 + 0x2000;
		break;
	case DP_IRQ_REG_SST4_SET1:
		irq_status_reg = SST1_INTERRUPT_STATUS_SET1 + 0x3000;
		break;
	case DP_IRQ_REG_SYSTEM:
	default:
		irq_status_reg = SYSTEM_IRQ_COMMON_STATUS;
		break;
	}

	val = dp_link_read(id, irq_status_reg);
	dp_link_write(id, irq_status_reg, ~0);

	return val;
}

static void dp_reg_set_daynamic_range(u32 id, u32 sst_id,
				      enum dynamic_range_type dynamic_range)
{
	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id,
			   DYNAMIC_RANGE_VAL(dynamic_range),
			   DYNAMIC_RANGE_MODE);
}

static void dp_reg_set_video_bist_mode(u32 id, u32 sst_id, u32 en)
{
	u32 val = en ? ~0 : 0;

	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id, val,
			   STRM_VALID_FORCE | STRM_VALID_CTRL);
	dp_link_write_mask(id, SST1_VIDEO_BIST_CONTROL + 0x1000 * sst_id, val,
			   BIST_EN);
}

static void dp_reg_video_format_setting(u32 id,
					struct dp_video_info dp_video_info)
{
	u32 val = 0;
	struct dp_support_video *vm = &dp_video_info.vm;

	u32 sst_id = dp_video_info.sst_id;

	val += vm->vactive;
	val += vm->vfront_porch;
	val += vm->vsync_len;
	val += vm->vback_porch;
	dp_link_write(id, SST1_VIDEO_VERTICAL_TOTAL_PIXELS + 0x1000 * sst_id,
		      val);

	val = 0;
	val += vm->hactive;
	val += vm->hfront_porch;
	val += vm->hsync_len;
	val += vm->hback_porch;
	dp_link_write(id, SST1_VIDEO_HORIZONTAL_TOTAL_PIXELS + 0x1000 * sst_id,
		      val);

	val = vm->vactive;
	dp_link_write(id, SST1_VIDEO_VERTICAL_ACTIVE + 0x1000 * sst_id, val);

	val = vm->vfront_porch;
	dp_link_write(id, SST1_VIDEO_VERTICAL_FRONT_PORCH + 0x1000 * sst_id,
		      val);

	val = vm->vback_porch;
	dp_link_write(id, SST1_VIDEO_VERTICAL_BACK_PORCH + 0x1000 * sst_id,
		      val);

	val = vm->hactive;
	dp_link_write(id, SST1_VIDEO_HORIZONTAL_ACTIVE + 0x1000 * sst_id, val);

	val = vm->hfront_porch;
	dp_link_write(id, SST1_VIDEO_HORIZONTAL_FRONT_PORCH + 0x1000 * sst_id,
		      val);

	val = vm->hback_porch;
	dp_link_write(id, SST1_VIDEO_HORIZONTAL_BACK_PORCH + 0x1000 * sst_id,
		      val);

	val = vm->vsync_pol;
	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id,
			   VSYNC_POLARITY_VAL(val), VSYNC_POLARITY);

	val = vm->hsync_pol;
	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id, val,
			   HSYNC_POLARITY);
}

static bool is_dsc_en(u32 id, u32 sst_id)
{
	u32 val = dp_link_read_mask(
		id, SST_REG(SST1_VIDEO_DSC_STREAM_CONTROL_0), DSC_ENABLE);

	return val ? true : false;
}

static void dp_reg_set_dsc_pps_sdp_control(u32 id, u32 sst_id)
{
	u32 val;

	val = PPS_SDP_UPDATE;
	dp_link_write(id, SST_REG(SST1_PPS_SDP_CONTROL), val);

	val |= PPS_SDP_FRAME_SEND_ENABLE;
	dp_link_write(id, SST_REG(SST1_PPS_SDP_CONTROL), val);
}

static void dp_reg_set_dsc_pps(u32 id, u32 sst_id, u8 *pps, u32 en)
{
	u32 pps_val;
	int i;

	/* Stop sending the PPS before clearing its payload. */
	if (!en)
		dp_link_write_mask(id, SST_REG(SST1_PPS_SDP_CONTROL), 0,
				   PPS_SDP_FRAME_SEND_ENABLE);

	for (i = 0; i < MAX_PPS_NUM; i += SZ_4) {
		/* Clear PPS */
		if (!en) {
			dp_link_write(id, SST_REG(SST1_PPS_SDP_PAYLOAD_0) + i,
				      0);
			continue;
		}

		pps_val = 0;
		pps_val |= PPS0xN(pps[i + 0]);
		pps_val |= PPS1xN(pps[i + 1]);
		pps_val |= PPS2xN(pps[i + 2]);
		pps_val |= PPS3xN(pps[i + 3]);

		dp_link_write(id, SST_REG(SST1_PPS_SDP_PAYLOAD_0) + i, pps_val);
		cal_log_debug(id, "PPS_SDP_PAYLOAD_%02d(%03d~%03d) 0x%.8X\n",
			      i / SZ_4, (i + SZ_4 - 1), i, pps_val);
	}

	if (en)
		dp_reg_set_dsc_pps_sdp_control(id, sst_id);
}

void dp_reg_set_fec_function(u32 id, bool enable)
{
	u32 val = enable ? ~0 : 0;

	dp_link_write_mask(id, PCS_DEBUG_CONTROL, ~val, FEC_DECODE_DIS_4TH_SEL);
	dp_link_write_mask(id, PCS_DEBUG_CONTROL, val, FEC_DECODE_EN_4TH_SEL);
	dp_link_write_mask(id, PCS_CONTROL, val, FEC_FUNC_EN);
}

static void dp_reg_set_dsc_en(u32 id, u32 sst_id, u32 slice_cnt, u32 en)
{
	u32 val = 0;

	if (slice_cnt > MAX_SLICE_COUNT && en) {
		cal_log_err(id, "slice count(%u) not supported\n", slice_cnt);
		slice_cnt = MAX_SLICE_COUNT;
	}

	if (en) {
		val |= DSC_ENABLE;
		val |= slice_cnt & SLICE_COUNT_PER_LINE;
	}

	dp_link_write(id, SST_REG(SST1_VIDEO_DSC_STREAM_CONTROL_0), val);
	cal_log_debug(id, "SST%u DSC_STREAM_CONTROL_0: %#x\n", sst_id + 1, val);

	/* Zuma Pro SST manages FEC for the compressed stream. */
	if (!exynos_dp_uses_atomic_stream_config() &&
	    dp_link_read_mask(id, PCS_CONTROL, FEC_READY))
		dp_reg_set_fec_function(id, en);
}

static void dp_reg_set_dsc_stream(u32 id, u32 sst_id, struct dp_dsc dsc, u32 en)
{
	u32 val[2] = {
		0,
	};
	int i;
	u8 slice_cnt = dsc.slice_count;
	u16 chunk_size = dsc.chunk_size;

	/* request disable but already disabled */
	if (!en && !is_dsc_en(id, sst_id))
		return;

	/* request enable but dsc is not required */
	if (en && !dsc.enable)
		return;

	for (i = 0; i < slice_cnt && en; i++) {
		if (i < MAX_SLICE_COUNT / 2)
			val[0] |= (chunk_size << (i % 2) * 16);
		else
			val[1] |= (chunk_size << (i % 2) * 16);
	}
	dp_link_write(id, SST_REG(SST1_VIDEO_DSC_STREAM_CONTROL_1), val[0]);
	dp_link_write(id, SST_REG(SST1_VIDEO_DSC_STREAM_CONTROL_2), val[1]);

	if (en) {
		cal_log_info(id, "SST%u, slice count(%u), chunk_size(%u)\n",
			     sst_id + 1, slice_cnt, chunk_size);

		cal_log_debug(id, "DSC_STREAM_CONTROL_1: %#x, CONTROL_2: %#x\n",
			      val[0], val[1]);
	}

	dp_reg_set_dsc_pps(id, sst_id, dsc.pps, en);
	dp_reg_set_dsc_en(id, sst_id, slice_cnt, en);
}

void dp_reg_set_dsc_fec(u32 id, u32 en)
{
	u32 val = en ? ~0 : 0;

	dp_link_write_mask(id, PCS_CONTROL, val, FEC_READY);
}

static u32 dp_reg_get_ls_clk(u32 id)
{
	u32 val;
	u32 ls_clk;

	val = dp_reg_phy_get_link_bw(id);

	if (val == LINK_RATE_8_1Gbps)
		ls_clk = 810000000;
	else if (val == LINK_RATE_5_4Gbps)
		ls_clk = 540000000;
	else if (val == LINK_RATE_2_7Gbps)
		ls_clk = 270000000;
	else /* LINK_RATE_1_62Gbps */
		ls_clk = 162000000;

	return ls_clk;
}

static void dp_reg_set_video_clock(u32 id, u32 sst_id, u32 pixelclock)
{
	u32 stream_clk = 0;
	u32 ls_clk = 0;
	u32 mvid_master = 0;
	u32 nvid_master = 0;

	stream_clk = pixelclock / 1000;
	ls_clk = dp_reg_get_ls_clk(id) / 1000;

	/*
	 * Halved again for the Synopsys combo PHY this SoC pairs the link with:
	 * the vendor divides the stream clock by 4 here and notes it is the
	 * PHY's requirement. The >> 1 this came with is the Samsung-PHY value,
	 * and it puts MVID out twice too large, so the sink recovers a pixel
	 * clock at double rate and shows nothing.
	 */
	mvid_master = stream_clk / 4;
	nvid_master = ls_clk;

	dp_link_write(id, SST1_MVID_MASTER_MODE + 0x1000 * sst_id, mvid_master);
	dp_link_write(id, SST1_NVID_MASTER_MODE + 0x1000 * sst_id, nvid_master);

	dp_link_write(id, SST1_MVID_SFR_CONFIGURE + 0x1000 * sst_id,
		      stream_clk);
	dp_link_write(id, SST1_NVID_SFR_CONFIGURE + 0x1000 * sst_id, ls_clk);
}

static void dp_reg_set_active_symbol(u32 id, u32 sst_id, u32 pixelclock, u8 bpc)
{
	u64 TU_off = 0; /* TU Size when FEC is off*/
	u64 TU_on = 0; /* TU Size when FEC is on*/
	u32 bpp = 0; /* Bit Per Pixel */
	u32 lanecount = 0;
	u32 bandwidth = 0;
	u32 integer_fec_off = 0;
	u32 fraction_fec_off = 0;
	u32 threshold_fec_off = 0;
	u32 integer_fec_on = 0;
	u32 fraction_fec_on = 0;
	u32 threshold_fec_on = 0;
	u32 clk = 0;

	switch (bpc) {
	case BPC_8:
		bpp = 24;
		break;
	case BPC_10:
		bpp = 30;
		break;
	default:
		bpp = 18;
		break;
	}

	/* if DSC on, bpp / 3 */
	if (is_dsc_en(id, sst_id))
		bpp /= 3;

	/* change to Mbps from bps of pixel clock*/
	clk = pixelclock / 1000;

	bandwidth = dp_reg_get_ls_clk(id) / 1000;
	/*
	 * Not MST_ENABLE: that register does not exist on this IP and the read
	 * returns whatever was last on the bus. An MST link trains to four
	 * lanes anyway, so the lane count already says so.
	 */
	lanecount = dp_reg_get_lane_count(id);

	TU_off = ((clk * bpp * 32) * 10000000000) / (lanecount * bandwidth * 8);
	TU_on = (TU_off * 1000) / 976;

	integer_fec_off = (u32)(TU_off / 10000000000);
	fraction_fec_off =
		(u32)((TU_off - (integer_fec_off * 10000000000)) / 10);
	integer_fec_on = (u32)(TU_on / 10000000000);
	fraction_fec_on = (u32)((TU_on - (integer_fec_on * 10000000000)) / 10);

	if (integer_fec_off <= 2)
		threshold_fec_off = 7;
	else if (integer_fec_off > 2 && integer_fec_off <= 5)
		threshold_fec_off = 8;
	else /* integer_fec_off > 5 */
		threshold_fec_off = 9;

	if (integer_fec_on <= 2)
		threshold_fec_on = 7;
	else if (integer_fec_on > 2 && integer_fec_on <= 5)
		threshold_fec_on = 8;
	else /* integer_fec_on > 5 */
		threshold_fec_on = 9;

	cal_log_debug(
		id,
		"fec_off(int: %d, frac: %d, thr: %d), fec_on(int: %d, frac: %d, thr: %d)\n",
		integer_fec_off, fraction_fec_off, threshold_fec_off,
		integer_fec_on, fraction_fec_on, threshold_fec_on);

	dp_link_write_mask(id,
			   SST1_ACTIVE_SYMBOL_INTEGER_FEC_OFF + 0x1000 * sst_id,
			   integer_fec_off, ACTIVE_SYMBOL_INTEGER_FEC_OFF);
	dp_link_write_mask(
		id, SST1_ACTIVE_SYMBOL_FRACTION_FEC_OFF + 0x1000 * sst_id,
		fraction_fec_off, ACTIVE_SYMBOL_FRACTION_FEC_OFF);
	dp_link_write_mask(
		id, SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_OFF + 0x1000 * sst_id,
		threshold_fec_off, ACTIVE_SYMBOL_THRESHOLD_FEC_OFF);
	/* Without the select, the threshold register above is ignored. */
	dp_link_write_mask(
		id, SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_OFF + 0x1000 * sst_id,
		~0, ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_OFF);

	dp_link_write_mask(id,
			   SST1_ACTIVE_SYMBOL_INTEGER_FEC_ON + 0x1000 * sst_id,
			   integer_fec_on, ACTIVE_SYMBOL_INTEGER_FEC_ON);
	dp_link_write_mask(id,
			   SST1_ACTIVE_SYMBOL_FRACTION_FEC_ON + 0x1000 * sst_id,
			   fraction_fec_on, ACTIVE_SYMBOL_FRACTION_FEC_ON);
	dp_link_write_mask(
		id, SST1_ACTIVE_SYMBOL_THRESHOLD_FEC_ON + 0x1000 * sst_id,
		threshold_fec_on, ACTIVE_SYMBOL_THRESHOLD_FEC_ON);
	dp_link_write_mask(
		id, SST1_ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_ON + 0x1000 * sst_id,
		~0, ACTIVE_SYMBOL_THRESHOLD_SEL_FEC_ON);
}

static void dp_reg_aux_ch_buf_clr(u32 id)
{
	dp_link_write_mask(id, AUX_BUFFER_CLEAR, 1, AUX_BUF_CLR);
}

static void dp_reg_aux_defer_ctrl(u32 id, u32 en)
{
	u32 val = en ? ~0 : 0;

	dp_link_write_mask(id, AUX_COMMAND_CONTROL, val, DEFER_CTRL_EN);
}

/* the two AUX lines trade places with a flipped Type-C plug */
static void dp_reg_set_aux_pn_inv(u32 id, bool inv)
{
	dp_link_write_mask(id, AUX_CONTROL, inv ? ~0 : 0, AUX_PN_INV);
}

/* 1800us reply window and no hardware retries, as the vendor: the engine
 * otherwise re-issues a deferred I2C request on its own, past our 50ms wait */
static void dp_reg_set_aux_reply_timeout(u32 id)
{
	dp_link_write_mask(id, AUX_CONTROL,
			   AUX_REPLY_TIMER_VAL(AUX_TIMEOUT_1800us),
			   AUX_REPLY_TIMER_MODE | AUX_RETRY_TIMER);
}

static void dp_reg_set_aux_ch_command(u32 id,
				      enum aux_ch_command_type aux_ch_mode)
{
	dp_link_write_mask(id, AUX_REQUEST_CONTROL, REQ_COMM_VAL(aux_ch_mode),
			   REQ_COMM);
}

static void dp_reg_set_aux_ch_address(u32 id, u32 aux_ch_address)
{
	dp_link_write_mask(id, AUX_REQUEST_CONTROL,
			   REQ_ADDR_VAL(aux_ch_address), REQ_ADDR);
}

static void dp_reg_set_aux_ch_length(u32 id, u32 aux_ch_length)
{
	dp_link_write_mask(id, AUX_REQUEST_CONTROL, aux_ch_length - 1,
			   REQ_LENGTH);
}

static void dp_reg_aux_ch_send_buf(u32 id, u8 *aux_ch_send_buf,
				   u32 aux_ch_length)
{
	int i;

	for (i = 0; i < aux_ch_length; i++) {
		dp_link_write_mask(id, AUX_TX_DATA_SET0 + ((i / 4) * 4),
				   (aux_ch_send_buf[i] << ((i % 4) * 8)),
				   (0x000000FF << ((i % 4) * 8)));
	}
}

static void dp_reg_aux_ch_received_buf(u32 id, u8 *aux_ch_received_buf,
				       u32 aux_ch_length)
{
	int i;

	for (i = 0; i < aux_ch_length; i++) {
		aux_ch_received_buf[i] =
			(dp_link_read_mask(id, AUX_RX_DATA_SET0 + ((i / 4) * 4),
					   0xFF << ((i % 4) * 8)) >>
			 (i % 4) * 8);
	}
}

static int dp_reg_set_aux_ch_operation_enable(u32 id)
{
	u32 cnt = 5000;
	u32 state;
	u32 val0, val1;

	dp_link_write_mask(id, AUX_TRANSACTION_START, 1, AUX_TRAN_START);

	do {
		state = dp_link_read(id, AUX_TRANSACTION_START) &
			AUX_TRAN_START;
		cnt--;
		udelay(10);
	} while (state && cnt);

	if (!cnt) {
		cal_log_err(id, "AUX_TRAN_START waiting timeout. CONTROL %#x REQ %#x CMD %#x ADDR_ONLY %#x MON1 %#x MON2 %#x\n",
			    dp_link_read(id, AUX_CONTROL),
			    dp_link_read(id, AUX_REQUEST_CONTROL),
			    dp_link_read(id, AUX_COMMAND_CONTROL),
			    dp_link_read(id, AUX_ADDR_ONLY_COMMAND),
			    dp_link_read(id, AUX_MONITOR_1),
			    dp_link_read(id, AUX_MONITOR_2));
		/* a start that never completes leaves the engine BUSY for good */
		dp_link_write_mask(id, SYSTEM_COMMON_FUNCTION_ENABLE, 0, AUX_FUNC_EN);
		dp_link_write_mask(id, AUX_CONTROL, ~0, AUX_POWER_DOWN);
		dp_link_write_mask(id, AUX_BUFFER_CLEAR, ~0, AUX_BUF_CLR);
		usleep_range(100, 200);
		dp_link_write_mask(id, AUX_CONTROL, 0, AUX_POWER_DOWN);
		dp_link_write_mask(id, SYSTEM_COMMON_FUNCTION_ENABLE, ~0, AUX_FUNC_EN);
		cal_log_err(id, "AUX reset: MON1 %#x\n", dp_link_read(id, AUX_MONITOR_1));
		return -ETIME;
	}

	val0 = dp_link_read(id, AUX_MONITOR_1);
	val1 = dp_link_read(id, AUX_MONITOR_2);

	/* NACK / DEFER / timeout replies are normal I2C-over-AUX traffic; DRM retries them */
	if ((val0 & AUX_CMD_STATUS) != 0x00 || val1 != 0x00) {
		cal_log_debug(id, "AUX_MONITOR_1 : 0x%X, AUX_MONITOR_2 : 0x%X\n",
			      val0, val1);
		cal_log_debug(
			id,
			"AUX_CONTROL : 0x%X, AUX_REQUEST_CONTROL : 0x%X, AUX_COMMAND_CONTROL : 0x%X\n",
			dp_link_read(id, AUX_CONTROL),
			dp_link_read(id, AUX_REQUEST_CONTROL),
			dp_link_read(id, AUX_COMMAND_CONTROL));

		/*
		 * A sink that did not answer inside the 1.8ms reply window
		 * needs 1.4ms before it is asked again; the vendor waits that
		 * long for a timeout and keeps the shorter 400us for every
		 * other error. Retrying a slow sink every 400us only burns the
		 * retry count, which is what the XReal glasses hit -- every
		 * DPCD read failing on a port where a quicker adapter works.
		 */
		if (AUX_CMD_STATUS_GET(val0) == AUX_CMD_STATUS_TIMEOUT_ERROR) {
			usleep_range(1400, 1410);
			return -ETIME;
		}

		usleep_range(400, 410);
		return -EIO;
	}

	return 0;
}

/*
 * A zero-length request is an I2C-over-AUX address-only transaction: DRM opens
 * and closes every I2C transfer with one. It has its own command register;
 * programming it as a normal request with length - 1 sends a 64-byte write the
 * sink never answers, so EDID reads failed and the AUX engine wedged behind it.
 */
static void dp_reg_set_aux_ch_addr_only(u32 id, bool en)
{
	dp_link_write_mask(id, AUX_ADDR_ONLY_COMMAND, en ? ADDR_ONLY_CMD : 0,
			   ADDR_ONLY_CMD);
}

/*
 * One AUX engine, two users: the HPD work's training and userspace
 * I2C-over-AUX (ddc probes via i2c-dev). Interleaved transactions wedge the
 * engine BUSY for good; the vendor never had a second user.
 */
static DEFINE_MUTEX(dp_aux_lock);

int dp_reg_aux_write(u32 id, u32 comm, u32 address, u32 length, u8 *data)
{
	int ret = 0;
	int retry_cnt = AUX_RETRY_COUNT;

	mutex_lock(&dp_aux_lock);
	while (retry_cnt > 0) {
		dp_reg_aux_ch_buf_clr(id);
		dp_reg_aux_defer_ctrl(id, 1);
		dp_reg_set_aux_reply_timeout(id);
		dp_reg_set_aux_ch_addr_only(id, !length);
		dp_reg_set_aux_ch_command(id, comm);
		dp_reg_set_aux_ch_address(id, address);
		if (length) {
			dp_reg_set_aux_ch_length(id, length);
			/* bit 0 of the command nibble is read; I2C writes carry data too */
			if (!(comm & 1))
				dp_reg_aux_ch_send_buf(id, data, length);
		}

		ret = dp_reg_set_aux_ch_operation_enable(id);
		dp_reg_set_aux_ch_addr_only(id, false);
		if (ret == 0) {
			ret = length;
			break;
		}
		retry_cnt--;
	}
	mutex_unlock(&dp_aux_lock);

	return ret;
}

int dp_reg_aux_read(u32 id, u32 comm, u32 address, u32 length, u8 *data)
{
	int ret = 0;
	int retry_cnt = AUX_RETRY_COUNT;

	mutex_lock(&dp_aux_lock);
	while (retry_cnt > 0) {
		dp_link_write(id, AUX_REQUEST_CONTROL, 0);
		dp_reg_set_aux_ch_addr_only(id, !length);
		dp_reg_set_aux_ch_command(id, comm);
		dp_reg_set_aux_ch_address(id, address);
		if (length)
			dp_reg_set_aux_ch_length(id, length);
		dp_reg_aux_ch_buf_clr(id);
		dp_reg_aux_defer_ctrl(id, 1);
		dp_reg_set_aux_reply_timeout(id);

		ret = dp_reg_set_aux_ch_operation_enable(id);
		dp_reg_set_aux_ch_addr_only(id, false);
		if (ret == 0) {
			if (length)
				dp_reg_aux_ch_received_buf(id, data, length);
			ret = length;
			break;
		}
		retry_cnt--;
	}
	mutex_unlock(&dp_aux_lock);

	return ret;
}

int dp_reg_dpcd_write_burst(u32 id, u32 address, u32 length, u8 *data)
{
	int ret = 0, transferred = 0;
	u32 i, buf_length, length_calculation;

	length_calculation = length;
	for (i = 0; i < length; i += AUX_DATA_BUF_COUNT) {
		if (length_calculation >= AUX_DATA_BUF_COUNT) {
			buf_length = AUX_DATA_BUF_COUNT;
			length_calculation -= AUX_DATA_BUF_COUNT;
		} else {
			buf_length = length % AUX_DATA_BUF_COUNT;
			length_calculation = 0;
		}

		ret = dp_reg_aux_write(id, DPCD_WRITE, address + i, buf_length,
				       data + i);
		if (ret <= 0) {
			cal_log_err(id, "DPCD write burst fail\n");
			break;
		}

		transferred += ret;
	}

	return transferred;
}

int dp_reg_dpcd_read_burst(u32 id, u32 address, u32 length, u8 *data)
{
	int ret = 0, transferred = 0;
	u32 i, buf_length, length_calculation;

	length_calculation = length;

	for (i = 0; i < length; i += AUX_DATA_BUF_COUNT) {
		if (length_calculation >= AUX_DATA_BUF_COUNT) {
			buf_length = AUX_DATA_BUF_COUNT;
			length_calculation -= AUX_DATA_BUF_COUNT;
		} else {
			buf_length = length % AUX_DATA_BUF_COUNT;
			length_calculation = 0;
		}

		ret = dp_reg_aux_read(id, DPCD_READ, address + i, buf_length,
				      data + i);
		if (ret <= 0) {
			cal_log_err(id, "DPCD read burst fail\n");
			break;
		}

		transferred += ret;
	}

	return transferred;
}

static void dp_reg_set_lane_map(u32 id, u32 lane0, u32 lane1, u32 lane2,
				u32 lane3)
{
	dp_link_write_mask(id, PCS_LANE_CONTROL, lane0, LANE0_MAP);
	dp_link_write_mask(id, PCS_LANE_CONTROL, LANE1_MAP_VAL(lane1),
			   LANE1_MAP);
	dp_link_write_mask(id, PCS_LANE_CONTROL, LANE2_MAP_VAL(lane2),
			   LANE2_MAP);
	dp_link_write_mask(id, PCS_LANE_CONTROL, LANE3_MAP_VAL(lane3),
			   LANE3_MAP);
}

static void dp_reg_set_lane_map_config(u32 id)
{
	dp_reg_set_lane_map(id, 0, 1, 2, 3);
}

void dp_reg_set_txclk(u32 id, bool from_phy)
{
	dp_link_write_mask(id, SYSTEM_CLK_CONTROL, from_phy ? ~0 : 0,
			   GFCLKMUX_SEL);
}

u32 dp_reg_get_gfmux_status(u32 id)
{
	return dp_link_read_mask(id, SYSTEM_CLK_CONTROL, GFMUX_STATUS_TXCLK) >> 8;
}

void dp_reg_set_snps_tx_clk(u32 id, u8 lane_cnt)
{
	u32 mask = lane_cnt ? GENMASK(lane_cnt - 1, 0) : 0;

	dp_link_write_mask(id, PCS_SNPS_PHY_DATAPATH_CONTROL, mask << 8,
			   SNPS_TX_CLK_RDY);
	dp_link_write_mask(id, PCS_SNPS_PHY_DATAPATH_CONTROL, mask,
			   SNPS_TX_CLK_EN);
}

void dp_reg_set_snps_tx_data_en(u32 id, u8 lane_cnt)
{
	u32 mask = lane_cnt ? GENMASK(lane_cnt - 1, 0) : 0;

	dp_link_write_mask(id, PCS_SNPS_PHY_DATAPATH_CONTROL, mask << 16,
			   SNPS_TX_DATA_EN);
}

static void dp_reg_set_infoframe_data(u32 id, u32 offset, const u8 *data,
				      u32 len)
{
	u32 word, i;

	for (i = 0; i < len; i += 4) {
		word = data[i];
		if (i + 1 < len)
			word |= data[i + 1] << 8;
		if (i + 2 < len)
			word |= data[i + 2] << 16;
		if (i + 3 < len)
			word |= data[i + 3] << 24;

		dp_link_write(id, offset + i, word);
	}
}

/*
 * The vendor sends both of these on every enable, between the video config and
 * VIDEO_EN. A sink bridging DP to HDMI builds its outgoing AVI InfoFrame from
 * ours, and will not produce an output without one.
 */
static void dp_reg_send_avi_infoframe(u32 id, u32 sst_id, const u8 *data,
				      u32 len)
{
	u32 offset = 0x1000 * sst_id;

	dp_reg_set_infoframe_data(id, SST1_INFOFRAME_AVI_PACKET_DATA_SET0 +
				  offset, data, len);
	dp_link_write_mask(id, SST1_INFOFRAME_UPDATE_CONTROL + offset, ~0,
			   AVI_INFO_UPDATE);
	dp_link_write_mask(id, SST1_INFOFRAME_SEND_CONTROL + offset, ~0,
			   AVI_INFO_SEND);
}

static void dp_reg_set_hdr_infoframe(u32 id, u32 sst_id, const u8 *payload)
{
	u32 offset = 0x1000 * sst_id;

	if (payload) {
		u8 data[32] = { 1, HDMI_DRM_INFOFRAME_SIZE };

		/* The HDR SDP data starts with the CTA version and length. */
		memcpy(data + 2, payload, HDMI_DRM_INFOFRAME_SIZE);
		dp_link_write_mask(id, SST1_INFOFRAME_SDP_VERSION_CONTROL + offset,
				   0, INFOFRAME_SDP_VERSION_SEL | INFOFRAME_SDP_HB3_SEL);
		dp_reg_set_infoframe_data(id, SST1_HDR_PACKET_DATA_SET_0 + offset,
					  data, sizeof(data));
		dp_link_write_mask(id, SST1_INFOFRAME_UPDATE_CONTROL + offset,
				   ~0, HDR_INFO_UPDATE);
	}

	dp_link_write_mask(id, SST1_INFOFRAME_SEND_CONTROL + offset,
			   payload ? ~0 : 0, HDR_INFO_SEND);
}

static void dp_reg_set_bt2020_vsc(u32 id, const struct exynos_dp_video_info *vi)
{
	const struct drm_dp_vsc_sdp vsc = {
		.sdp_type = DP_SDP_VSC,
		.revision = 0x5,
		.length = 0x13,
		.pixelformat = DP_PIXELFORMAT_RGB,
		.colorimetry = DP_COLORIMETRY_BT2020_RGB,
		.bpc = vi->bpc,
		.dynamic_range = vi->dyn_range == CEA_RANGE ?
				 DP_DYNAMIC_RANGE_CTA : DP_DYNAMIC_RANGE_VESA,
		.content_type = DP_CONTENT_TYPE_NOT_DEFINED,
	};
	const u32 offset = 0x1000 * vi->sst_id;
	const u32 ctrl = SST1_VSC_SDP_CONTROL_1 + offset;
	struct dp_sdp sdp;
	const u8 *data = (const u8 *)&sdp;
	unsigned int i;
	u32 value;

	dp_link_write_mask(id, ctrl, 0, VSC_SDP_FRAME_SEND_ENABLE);
	if (drm_dp_vsc_sdp_pack(&vsc, &sdp) < 0)
		return;

	for (i = 0; i < sizeof(sdp); i += sizeof(u32))
		dp_link_write(id, SST1_VSC_SDP_DATA_PAYLOAD_FIFO + offset,
			      get_unaligned_le32(data + i));

	value = FIELD_PREP(VSC_TOTAL_BYTES_IN_SDP, sizeof(sdp)) | VSC_SDP_UPDATE;
	dp_link_write_mask(id, ctrl, value, VSC_TOTAL_BYTES_IN_SDP | VSC_SDP_UPDATE);
	dp_link_write_mask(id, ctrl, ~0, VSC_SDP_FRAME_SEND_ENABLE);
}

static void dp_reg_send_spd_infoframe(u32 id, u32 sst_id)
{
	u32 offset = 0x1000 * sst_id;
	u8 data[SPD_INFOFRAME_LENGTH] = { 0 };

	memcpy(&data[0], "Google", 6);	/* vendor name, bytes 1-8 */
	memcpy(&data[8], "Pixel", 5);	/* product description, bytes 9-24 */

	dp_link_write_mask(id, SST1_INFOFRAME_SPD_PACKET_TYPE + offset,
			   INFOFRAME_PACKET_TYPE_SPD, SPD_TYPE);
	dp_reg_set_infoframe_data(id, SST1_INFOFRAME_SPD_PACKET_DATA_SET0 +
				  offset, data, sizeof(data));
	dp_link_write_mask(id, SST1_INFOFRAME_UPDATE_CONTROL + offset, ~0,
			   SPD_INFO_UPDATE);
	dp_link_write_mask(id, SST1_INFOFRAME_SEND_CONTROL + offset, ~0,
			   SPD_INFO_SEND);
}

static void dp_reg_lh_p_ch_power(u32 id, u32 sst_id, u32 en)
{
	u32 cnt = 20 * 1000; /* wait 1ms */
	u32 state;
	u32 reg_offset = 0;
	u32 val;

	val = en ? ~0 : 0;

	switch (sst_id) {
	case 3:
		reg_offset = SYSTEM_SST4_FUNCTION_ENABLE;
		break;
	case 2:
		reg_offset = SYSTEM_SST3_FUNCTION_ENABLE;
		break;
	case 1:
		reg_offset = SYSTEM_SST2_FUNCTION_ENABLE;
		break;
	case 0:
	default:
		reg_offset = SYSTEM_SST1_FUNCTION_ENABLE;
	}

	dp_link_write_mask(id, reg_offset, val, SST1_LH_PWR_ON);

	/*
	 * cal_read_mask() does not shift, so the status reads back as 0 or
	 * SST1_LH_PWR_ON_STATUS, never as 1. Comparing it against @en directly
	 * never matched, so this always ran the full count and then reported
	 * nothing: the error test below was inverted too, firing only when the
	 * channel *had* come up on the last iteration. The pixel channel has
	 * never actually been confirmed powered.
	 */
	do {
		state = !!dp_link_read_mask(id, reg_offset,
					    SST1_LH_PWR_ON_STATUS);
		cnt--;
		udelay(1);
	} while ((en ^ state) && cnt);

	if ((en ^ state) && !cnt) {
		cal_log_err(id, "%s on is timeout[%d].\n", __func__, state);
		cal_log_err(id, "SYSTEM_CLK_CONTROL[0x%08x]\n",
			    dp_link_read(id, SYSTEM_CLK_CONTROL));
		cal_log_err(id, "SYSTEM_PLL_LOCK_CONTROL[0x%08x]\n",
			    dp_link_read(id, SYSTEM_PLL_LOCK_CONTROL));
		cal_log_err(id, "SYSTEM_DEBUG[0x%08x]\n",
			    dp_link_read(id, SYSTEM_DEBUG));
		cal_log_err(id, "SYSTEM_DEBUG_LH_PCH[0x%08x]\n",
			    dp_link_read(id, SYSTEM_DEBUG_LH_PCH));
		cal_log_err(id, "SST%d_VIDEO_CONTROL[0x%08x]\n", sst_id + 1,
			    dp_link_read(id,
					 SST1_VIDEO_CONTROL + 0x1000 * sst_id));
		cal_log_err(id, "SST%d_VIDEO_DEBUG_FSM_STATE[0x%08x]\n",
			    sst_id + 1,
			    dp_link_read(id, SST1_VIDEO_DEBUG_FSM_STATE +
						     0x1000 * sst_id));
		cal_log_err(id, "SST%d_VIDEO_DEBUG_MAPI[0x%08x]\n", sst_id + 1,
			    dp_link_read(id, SST1_VIDEO_DEBUG_MAPI +
						     0x1000 * sst_id));
		cal_log_err(id, "SYSTEM_SW_FUNCTION_ENABLE[0x%08x]\n",
			    dp_link_read(id, SYSTEM_SW_FUNCTION_ENABLE));
		cal_log_err(id, "SYSTEM_COMMON_FUNCTION_ENABLE[0x%08x]\n",
			    dp_link_read(id, SYSTEM_COMMON_FUNCTION_ENABLE));
		cal_log_err(id, "SYSTEM_SST%d_FUNCTION_ENABLE[0x%08x]\n",
			    sst_id + 1, dp_link_read(id, reg_offset));
	}
}

static void dp_reg_sw_function_en(u32 id, u32 en)
{
	dp_link_write_mask(id, SYSTEM_SW_FUNCTION_ENABLE, en, SW_FUNC_EN);
}

int dp_reg_get_link_clock(u32 id)
{
	int val = 0;

	val = dp_link_read_mask(id, SYSTEM_CLK_CONTROL, GFMUX_STATUS_TXCLK);

	/* If PHY_PLL goes to lock and video data is transferred from DECON
	   then GFMUX_STATUS_TXCLK changes from OSC_CLK to TXCLK */
	return val & GFMUX_STATUS_TXCLK_ON;
}

bool dp_reg_get_sst_pstate(u32 id)
{
	u32 val = 0;

	u32 mask = SST1_LH_PSTATE | SST2_LH_PSTATE | SST3_LH_PSTATE |
		   SST4_LH_PSTATE;
	val = dp_link_read_mask(id, SYSTEM_DEBUG_LH_PCH, mask);

	if (val)
		return true;
	else
		return false;
}

static u32 dp_reg_get_lh_power_status(u32 id, u32 sst_id)
{
	u32 val = 0;
	u32 reg_offset = 0;

	switch (sst_id) {
	case 0:
		reg_offset = SYSTEM_SST1_FUNCTION_ENABLE;
		break;
	case 1:
		reg_offset = SYSTEM_SST2_FUNCTION_ENABLE;
		break;
	case 2:
		reg_offset = SYSTEM_SST3_FUNCTION_ENABLE;
		break;
	case 3:
		reg_offset = SYSTEM_SST4_FUNCTION_ENABLE;
		break;
	default:
		reg_offset = SYSTEM_SST1_FUNCTION_ENABLE;
	}

	val = dp_link_read_mask(id, reg_offset, SST1_LH_PWR_ON_STATUS);
	val |= dp_link_read_mask(id, reg_offset, SST1_VIDEO_FUNC_EN);

	return val;
}

static void dp_reg_phy_init(u32 id)
{
	dp_reg_phy_reset(id, 1);
	dp_reg_phy_init_setting(id);
	dp_reg_phy_mode_setting(id);
	dp_reg_phy_ssc_enable(id, 0);
	dp_reg_phy_reset(id, 0);
	/*
	 * No PLL lock to wait for here: everything above writes the Samsung PHY
	 * block, which is unmapped on this SoC. The Synopsys MPLLB is programmed
	 * from link training, and that is where the lock is waited on.
	 */
}

void dp_reg_phy_disable(u32 id)
{
	dp_reg_phy_reset(id, 1);
	dp_phy_write(id, CMN_REG00A2, 0x00);
}

void dp_reg_init(u32 id)
{
	dp_reg_phy_init(id);
	dp_reg_common_function_enable(id, 1);
	dp_reg_sw_function_en(id, 1);
	dp_reg_set_lane_map_config(id);
}

void dp_reg_deinit(u32 id)
{
	dp_reg_common_function_enable(id, 0);
	dp_reg_sw_function_en(id, 0);
}

static u8 dp_reg_find_hw_bpc_value(u8 bpc)
{
	u8 ret;
	switch (bpc) {
	case 6:
		ret = BPC_6;
		break;
	case 8:
		ret = BPC_8;
		break;
	case 10:
		ret = BPC_10;
		break;
	default:
		ret = BPC_8;
		break;
	}

	return ret;
}

void dp_reg_set_video_config(u32 id, struct dp_video_info dp_video_info)
{
	u32 sst_id = -1;
	u8 bpc = 0;
	u8 range = 0;

	sst_id = dp_video_info.sst_id;
	bpc = dp_reg_find_hw_bpc_value(dp_video_info.bpc);
	range = dp_video_info.dyn_range;

	dp_reg_set_daynamic_range(id, sst_id, (range) ? CEA_RANGE : VESA_RANGE);
	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id,
			   BPC_VAL(bpc), BPC); /* 0 : 6bits, 1 : 8bits */
	dp_link_write_mask(id, SST1_VIDEO_CONTROL + 0x1000 * sst_id, 0,
			   COLOR_FORMAT); /* RGB */
	dp_reg_video_format_setting(id, dp_video_info);
	dp_reg_set_video_clock(id, sst_id, dp_video_info.vm.pixelclock);
	/* DSC: Note that dsc_en should be called first to set active_symbol properly */
	dp_reg_set_dsc_stream(id, sst_id, dp_video_info.dsc, 1);
	dp_reg_set_active_symbol(id, sst_id, dp_video_info.vm.pixelclock, bpc);
	dp_link_write_mask(id, SST1_VIDEO_MASTER_TIMING_GEN + 0x1000 * sst_id,
			   ~0, VIDEO_MASTER_TIME_GEN);
	dp_link_write_mask(id, SST1_MAIN_CONTROL + 0x1000 * sst_id, 0,
			   VIDEO_MODE);
}

void dp_reg_set_bist_video_config(u32 id, struct dp_video_info dp_video_info,
				  u8 type)
{
	u32 sst_id = -1;
	u8 bpc = 0;
	u8 range = 0;

	sst_id = dp_video_info.sst_id;
	bpc = dp_reg_find_hw_bpc_value(dp_video_info.bpc);
	range = dp_video_info.dyn_range;

	if (type < CTS_COLOR_RAMP) {
		dp_reg_set_video_config(id, dp_video_info);
		dp_link_write_mask(id,
				   SST1_VIDEO_BIST_CONTROL + 0x1000 * sst_id,
				   type, BIST_TYPE);
		dp_link_write_mask(id,
				   SST1_VIDEO_BIST_CONTROL + 0x1000 * sst_id, 0,
				   CTS_BIST_EN);
	} else {
		if (type == CTS_COLOR_SQUARE_CEA)
			dp_video_info.dyn_range = CEA_RANGE;
		else
			dp_video_info.dyn_range = VESA_RANGE;
		dp_reg_set_video_config(id, dp_video_info);

		dp_link_write_mask(id,
				   SST1_VIDEO_BIST_CONTROL + 0x1000 * sst_id,
				   CTS_BIST_TYPE_VAL(type - CTS_COLOR_RAMP),
				   CTS_BIST_TYPE);
		dp_link_write_mask(id,
				   SST1_VIDEO_BIST_CONTROL + 0x1000 * sst_id,
				   ~0, CTS_BIST_EN);
	}

	dp_reg_set_video_bist_mode(id, sst_id, 1);

	cal_log_info(
		id, "set bist video config res:%dx%d range:%d bpc:%d type:%d\n",
		dp_video_info.vm.hactive, dp_video_info.vm.vactive,
		(range) ? 1 : 0, (bpc) ? 1 : 0, type);
}

/* level bit, not self-clearing: left set it holds the FIFO in clear and no video comes out */
static void dp_reg_clear_mapi_fifo(u32 id, u32 sst_id)
{
	dp_link_write_mask(id, SST1_MAIN_FIFO_CONTROL + 0x1000 * sst_id, ~0,
			   CLEAR_MAPI_FIFO);
	udelay(1);
	dp_link_write_mask(id, SST1_MAIN_FIFO_CONTROL + 0x1000 * sst_id, 0,
			   CLEAR_MAPI_FIFO);
}

void dp_reg_start(u32 id, u32 sst_id)
{
	dp_reg_sst_function_enable(id, sst_id, 1);
	dp_reg_set_sst_stream_enable(id, sst_id, 1);
	dp_reg_set_sst_interrupt_mask(id, sst_id, VIDEO_FIFO_UNDER_FLOW_MASK,
				      1);
	/*
	 * Long-hop pixel channel first, and only then video: the vendor's
	 * dp_hw_start() powers it up, waits for it, and treats a failure as
	 * fatal before it sets VIDEO_EN.
	 */
	dp_reg_lh_p_ch_power(id, sst_id, 1);
	/*
	 * The unplug path cleared this FIFO while the DECON was still pushing
	 * pixels into it (the compositor disables the CRTC ~200 ms later), so
	 * a sink that cycles HPD mid-stream leaves a partial frame here. The
	 * stream then starts that many pixels late: picture shifted with a
	 * wrap, one underflow per frame, and no DECON start phase changes it.
	 */
	dp_reg_clear_mapi_fifo(id, sst_id);
	dp_link_write_mask(id, SST1_VIDEO_ENABLE + 0x1000 * sst_id, 1,
			   VIDEO_EN);
}

static void dp_reg_wait_vsync_interrupt_status(u32 id, u32 sst_id)
{
	u32 cnt = 500; /* waiting time:50ms */
	u32 state;
	u32 irq_status_reg = SST1_INTERRUPT_STATUS_SET0 + (0x1000 * sst_id);

	do {
		state = dp_link_read_mask(id, irq_status_reg, VSYNC_DET_MASK);
		cnt--;
		udelay(100);
	} while (!state && cnt);

	if (!cnt)
		cal_log_err(id, "%s is timeout.\n", __func__);
}

static void dp_reg_stop_stream(u32 id, u32 sst_id, bool wait_vsync)
{
	u32 offset = 0x1000 * sst_id;
	struct dp_video_info dp_vi;

	memset(&dp_vi, 0, sizeof(struct dp_video_info));

	if (!dp_reg_get_lh_power_status(id, sst_id)) {
		cal_log_info(id, "already IDLE status(sst=%d)\n", sst_id);
		return;
	}

	dp_reg_set_sst_interrupt_mask(id, sst_id, VIDEO_FIFO_UNDER_FLOW_MASK,
				      0);
	dp_link_write_mask(id, SST1_VIDEO_ENABLE + offset, 0, VIDEO_EN);
	dp_reg_get_int_and_clear(id, DP_IRQ_REG_SST1_SET0 + sst_id);
	if (wait_vsync)
		dp_reg_wait_vsync_interrupt_status(id, sst_id);
	dp_link_write_mask(id, SST1_VIDEO_MASTER_TIMING_GEN + offset, 0,
			   VIDEO_MASTER_TIME_GEN);
	dp_link_write_mask(id, SST1_VIDEO_ENABLE + offset, 0, VIDEO_EN);
	dp_reg_lh_p_ch_power(id, sst_id, 0);

	/* DSC: DSC disable should be called after checking check LH_PWR_ON_STATUS[5] = 1'b0 */
	dp_reg_set_dsc_stream(id, sst_id, dp_vi.dsc, 0);

	dp_reg_clear_mapi_fifo(id, sst_id);
	dp_reg_get_int_and_clear(id, DP_IRQ_REG_SST1_SET0 + sst_id);
	dp_reg_set_sst_stream_enable(id, sst_id, 0);
}

void dp_reg_stop(u32 id, u32 sst_id)
{
	dp_reg_stop_stream(id, sst_id, true);
}

void dp_reg_set_mst_en(u32 id, u32 en)
{
	u32 val = en ? ~0 : 0;
	dp_link_write_mask(id, MST_ENABLE, val, MST_EN);
}

void dp_reg_set_strm_x_y(u32 id, u32 sst_id, u32 x_val, u32 y_val)
{
	cal_log_info(id, "SST:%d, x:%d, y:%d\n", sst_id + 1, x_val, y_val);
	dp_link_write_mask(id, MST_STREAM_X_VALUE(sst_id), x_val, STRM_VALUE);
	dp_link_write_mask(id, MST_STREAM_Y_VALUE(sst_id), y_val, STRM_VALUE);
}

void dp_reg_set_vcpi_timeslot(u32 id, u32 sst_id, u32 start, u32 size)
{
	int i;
	u32 val[8] = {0, }, shift_val;
	int timeslot_start = start - 1;
	int timeslot_end = timeslot_start + size;
	int start_offset = timeslot_start / 8;
	int end_offset = timeslot_end / 8;

	if (timeslot_end <= MAX_VC_PAYLOAD_TIMESLOT) {
		val[start_offset] =
			dp_link_read(id, MST_VC_PAYLOAD_ID_TIMESLOT_01_08 +
						 4 * start_offset);

		for (i = timeslot_start; i < timeslot_end; i++) {
			/* bit masking first */
			shift_val = 28 - ((i * 4) % 32);
			val[i / 8] &= VC_PAYLOAD_ID_MASK(shift_val);
			/* save sst_id into timeslot bit */
			val[i / 8] |= sst_id << shift_val;
		}

		for (i = start_offset; i <= end_offset; i++)
			dp_link_write(id,
				      MST_VC_PAYLOAD_ID_TIMESLOT_01_08 + 4 * i,
				      val[i]);
	} else {
		cal_log_err(id, "Over MAX_VC_PAYLOAD_TIMESLOT\n");
	}

	for (i = start_offset; i <= end_offset; i++)
		cal_log_info(id, "MST_VC_PAYLOAD_ID_TIMESLOT_%d = 0x%8x\n", i,
			     dp_link_read(id, MST_VC_PAYLOAD_ID_TIMESLOT_01_08 +
						      4 * i));
}

static void dp_reg_reset_vcpi_timeslot(u32 id)
{
	u32 i;

	for (i = MST_VC_PAYLOAD_ID_TIMESLOT_01_08;
	     i <= MST_VC_PAYLOAD_ID_TIMESLOT_57_63; i += 4)
		dp_link_write(id, i, 0);
}

void dp_reg_remove_vcpi_timeslot(u32 id, u32 sst_id)
{
	int i;
	int idx = 0;
	int vcpi_idx[5] = {
		0,
	};
	int vcpi_num[5] = {
		0,
	};
	int vcpi_start = 0;
	u32 tmp;
	u32 sst_idx = sst_id + 1;

	if (!dp_link_read_mask(id, MST_ENABLE, MST_EN))
		return;

	for (i = 0; i <= MAX_VC_PAYLOAD_TIMESLOT; i++) {
		tmp = dp_link_read_mask(id,
					MST_VC_PAYLOAD_ID_TIMESLOT_01_08 +
						(4 * (int)(i / 8)),
					0x7 << (28 - (i % 8) * 4)) >>
		      (28 - (i % 8) * 4);
		if (sst_idx != tmp)
			vcpi_num[tmp]++;

		if (i == 0)
			vcpi_idx[idx] = tmp;
		else if (vcpi_idx[idx] != tmp) {
			idx++;
			vcpi_idx[idx] = tmp;
		}
	}

	dp_reg_reset_vcpi_timeslot(id);
	for (i = 0; i <= MAX_SST_CNT; i++) {
		if (i > 0)
			vcpi_start += vcpi_num[vcpi_idx[i - 1]];

		if (vcpi_num[vcpi_idx[i]] && vcpi_idx[i]) {
			dp_reg_set_vcpi_timeslot(id, vcpi_idx[i],
						 vcpi_start + 1,
						 vcpi_num[vcpi_idx[i]]);
		}
	}
}

int dp_reg_wait_for_vcpi_update(u32 id)
{
	u32 cnt = 3000;
	u32 val;

	dp_link_write(id, MST_VC_PAYLOAD_UPDATE_FLAG, VC_PAYLOAD_UPDATE_FLAG);

	do {
		val = dp_link_read(id, MST_VC_PAYLOAD_UPDATE_FLAG) &
		      VC_PAYLOAD_UPDATE_FLAG;
		cnt--;
		udelay(10);
	} while (val && cnt);

	if (!cnt) {
		cal_log_err(id, "MST_VC_PAYLOAD_UPDATE_FLAG wait timeout.\n");
		return -ETIMEDOUT;
	}

	return 0;
}

void dp_reg_set_mst_always_sent_act(u32 id, u32 en)
{
	u32 val;

	val = en ? ~0 : 0;
	/*
	 * MST_ETC_OPTION : 0x2070 : ALLOCATE_TIMESLOT_CHECK_TO_ACT[1]
	 * L : if VC_PAYLOAD Table is not updated, ACT is not sent.
	 * H : 'Always sent ACT' after ECF change
	 */
	dp_link_write_mask(id, MST_ETC_OPTION, val,
			   ALLOCATE_TIMESLOT_CHECK_TO_ACT);
}

u32 dp_reg_read_vcpi_timeslot(u32 id, u32 index)
{
	if (index >= NUM_VC_PAYLOAD_SLOT)
		index = NUM_VC_PAYLOAD_SLOT - 1;

	return dp_link_read(id, MST_VC_PAYLOAD_ID_TIMESLOT_01_08 + 4 * index);
}


#define DEV_NAME "exynos_dp"
#define DEFAULT_BPC 8 /* DP supports at least 8 bpc */

struct dp_dev_data {
	const enum chip_version version;
};

int exynos_drm_dp_dump_sfr(struct exynos_dp_subdev *subdev)
{
	if (!subdev || !subdev->dev)
		return -ENXIO;

	if (subdev->state == DP_STATE_OFF)
		return -EBUSY;

	/*
	 * The per-version register dump this used to call was never ported, so
	 * there is nothing here to serialise against the console.
	 */
	return 0;
}

void exynos_drm_dp_dpcd_status_dump(struct exynos_dp_subdev *dp)
{
	u8 max_lane;
	u8 link_lane = dp->lt_info.lane_cnt;
	int max_rate;
	int link_rate = drm_dp_bw_code_to_link_rate(dp->lt_info.link_rate);
	bool enhance, tps3, tps4, dsc;
	u8 info[DP_LINK_STATUS_SIZE] = { };

	max_rate	= drm_dp_max_link_rate(dp->dpcd);
	max_lane	= drm_dp_max_lane_count(dp->dpcd);
	enhance		= drm_dp_enhanced_frame_cap(dp->dpcd);
	tps3		= drm_dp_tps3_supported(dp->dpcd);
	tps4		= drm_dp_tps4_supported(dp->dpcd);
	dsc		= drm_dp_sink_supports_dsc(dp->dsc_dpcd);

	drm_dp_dpcd_read(&dp->aux, DP_SINK_COUNT, info, DP_LINK_STATUS_SIZE);
	dp_log_lt(dp, "======= DP%d DPCD Link/Sink Dump =======\n", dp->id);
	dp_log_lt(dp, "SINK:: RATE(%d) LANE(%d) ENHANCED(%d)\n",
			max_rate, max_lane, enhance);
	dp_log_lt(dp, "       TPS3(%d) TPS4(%d)\n",
			tps3, tps4);
	dp_log_lt(dp, "Link:: RATE(%d) LANE(%d)\n",
			link_rate, link_lane);
	dp_log_lt(dp, "DPCD(0x200~205) %*ph\n", DP_LINK_STATUS_SIZE, info);

	if (dsc) {
		drm_dp_dpcd_readb(&dp->aux, 0x20F, &info[0]);
		dp_log_lt(dp, "DSC_STATUS(0x20f):: %#2x\n", info[0]);

		drm_dp_dpcd_read(&dp->aux, DP_FEC_STATUS, info,
				DP_FEC_ERROR_COUNT_MSB - DP_FEC_STATUS);
		dp_log_lt(dp, "FEC_STATUS(0x280~281):: %#2x, %#2x\n",
				info[0], info[1]);
	}
	dp_log_lt(dp, "======= DP%d                     =======\n", dp->id);
}

static bool exynos_drm_dp_check_dpcd_status(struct exynos_dp_subdev *dp)
{
	u8 link_status[DP_LINK_STATUS_SIZE];
	int link_rate = drm_dp_bw_code_to_link_rate(dp->lt_info.link_rate);
	u8 link_lane = dp->lt_info.lane_cnt;
	bool status_err = false;

	if (drm_dp_dpcd_read_link_status(&dp->aux, link_status) < 0) {
		dp_log_err(dp->dev, "cannot read the link status\n");
		return true;
	}

	if (!drm_dp_clock_recovery_ok(link_status, link_lane)) {
		dp_log_err(dp->dev, "failed w/ LANE_CR_DONE(0x202~0x203)\n");
		status_err = true;
	}

	if (!drm_dp_channel_eq_ok(link_status, link_lane)) {
		dp_log_err(dp->dev, "failed w/ INTERLANE_ALIGN_DONE(0x204)\n");
		status_err = true;
	}

	if (link_rate > drm_dp_max_link_rate(dp->dpcd)) {
		dp_log_err(dp->dev, "failed w/ MAX_LINK_RATE\n");
		status_err = true;
	}

	if (link_lane > drm_dp_max_lane_count(dp->dpcd)) {
		dp_log_err(dp->dev, "failed w/ MAX_LINK_LANE\n");
		status_err = true;
	}

	if (status_err)
		exynos_drm_dp_dpcd_status_dump(dp);

	if (dp->dp_debug.debug_hpd_irq)
		return true;

	return status_err;
}

void exynos_drm_dp_set_normal_data(struct exynos_dp_subdev *dp)
{
	dp_reg_set_training_pattern(dp->id, NORAMAL_DATA);
	dp_reg_scrambling_enable(dp->id, 1);
}

static int exynos_drm_dp_start(struct exynos_dp_subdev *dp);
static void exynos_drm_dp_audio_stream_on(struct exynos_drm_dp *dp);
static void exynos_drm_dp_audio_stream_off(struct exynos_drm_dp *dp);
static void exynos_drm_dp_stop(struct exynos_dp_subdev *dp);
static void exynos_dp_pack_hdr(struct exynos_dp_video_info *vi,
			       const struct drm_connector_state *state)
{
	struct hdmi_drm_infoframe frame;
	u8 buf[HDMI_INFOFRAME_SIZE(DRM)];

	if (drm_hdmi_infoframe_set_hdr_metadata(&frame, state) ||
	    hdmi_drm_infoframe_pack(&frame, buf, sizeof(buf)) < 0)
		return;

	/* Keep the CTA payload for the Exynos HDR SDP registers. */
	memcpy(vi->hdr_data, buf + HDMI_INFOFRAME_HEADER_SIZE, sizeof(vi->hdr_data));
	vi->hdr_enabled = true;
}

static void exynos_drm_dp_mode_set(struct drm_encoder *encoder,
		const struct drm_display_mode *mode,
		const struct drm_display_mode *adjusted_mode);

/* How long to wait after each failed training of a link just plugged in, in ms */
static const unsigned int dp_plug_retry_ms[] = {
	500, 500, 500, 2000, 5000, 10000
};

static void exynos_drm_dp_hpd_changed(struct exynos_dp_subdev *dp, int state)
{
	struct device *dev = dp->dev;
	int ret;

	if (dp->hpd_state == state) {
		dp_log_info(dev, "hpd same state skip %x\n", state);
		return;
	}

	if (dp->hpd_state == HPD_CHECK) {
		dp_log_info(dev, "hpd is being checked\n");
		return;
	}

	dp_log_info(dev, "hpd state cur:%d -> new:%d\n", dp->hpd_state, state);

	if (state) {
		dp->hpd_state = HPD_CHECK;
		if (!dp->training_state) {
			/*
			 * Nothing has touched the link block yet: the bind-time
			 * start() returns early while no sink is attached, so
			 * the soft reset, the common function enables and the
			 * PHY's AUX power all still have to happen -- before
			 * the first DPCD read, which is what AUX carries.
			 */
			ret = exynos_drm_dp_start(dp);
			if (ret < 0)
				goto HPD_FAIL;

			ret = exynos_drm_dp_link_training(dp);
			if (ret < 0)
				goto HPD_FAIL;
		}
		dp->failed_trainings = 0;
		dp->training_state = true;
		dp->hpd_state = HPD_PLUG;

		if (state == HPD_PLUG && dp->detect)
			dp->detect(dev);
	} else {
		dp->hpd_state = HPD_UNPLUG;
		/* a next try that waits is not for what is plugged in next */
		cancel_delayed_work(&dp->hpd_irq_work);
		dp->failed_trainings = 0;
		dp->lost_trainings = 0;
		exynos_drm_dp_stop(dp);
		dp->training_state = false;
		/* so the next plug runs start() again rather than skipping it */
		dp->state = DP_STATE_OFF;
		WRITE_ONCE(dp->stream_start_failures, 0);

		if (dp->detect)
			dp->detect(dev);
	}

	dp_log_info(dp->dev, "hpd state goto %s\n", state ? "plug" : "unplug");
	return;

HPD_FAIL:
	dp_log_err(dev, "link training is failed\n");
	exynos_drm_dp_stop(dp);
	dp->training_state = false;
	dp->hpd_state = HPD_LT_FAILED;

	/* Some sinks are not ready yet when they say that they are there. */
	if (dp->failed_trainings < ARRAY_SIZE(dp_plug_retry_ms))
		queue_delayed_work(dp->dp_wq, &dp->hpd_plug_work,
				   msecs_to_jiffies(dp_plug_retry_ms[dp->failed_trainings]));
	dp->failed_trainings++;
}

static irqreturn_t exynos_drm_dp_irq(int irq, void *dev_id)
{
	struct exynos_dp_subdev *dp = dev_id;
	struct device *dev = dp->dev;
	u32 irq_type = 0, val;
	int i = 0;
	unsigned long flags;

	spin_lock_irqsave(&dp->slock, flags);

	/* common interrupt */
	irq_type = dp_reg_get_int_and_clear(dp->id, DP_IRQ_REG_SYSTEM);

	if (irq_type & DP_IRQ_HPD_CHG)
		dp_log_dbg(dev, "HPD_CHG detect\n");

	if (irq_type & DP_IRQ_HPD_LOST) {
		queue_delayed_work(dp->dp_wq, &dp->hpd_unplug_work, 0);
		dp_log_info(dev, "HPD_LOST detect\n");
	}

	if (irq_type & DP_IRQ_HPD_IRQ_FLAG) {
		queue_delayed_work(dp->dp_wq, &dp->hpd_irq_work, 0);
		dp_log_info(dev, "HPD_IRQ detect\n");
	}

	if (irq_type & DP_IRQ_HPD_PLUG_INT) {
		queue_delayed_work(dp->dp_wq, &dp->hpd_plug_work, 0);
		dp_log_info(dev, "HPD_PLUG detect\n");
	}

	if (irq_type)
		dp_log_dbg(dev, "DP_IRQ_REG_SYSTEM=%#x\n", irq_type);

	/* SST1~4 interrupt */
	for (i = 0; i < MAX_SST_CNT; i++) {
		val = dp_reg_get_int_and_clear(dp->id, DP_IRQ_REG_SST1_SET0 + i);

		/* once per frame for the whole stream = a stale MAPI FIFO at start, see dp_reg_start */
		if (val & DP_IRQ_MAPI_FIFO_UNDER_FLOW)
			dp_log_errl(dev, "SST%d FIFO_UNDER_FLOW=%#x\n",
					i + 1, val);
	}

	spin_unlock_irqrestore(&dp->slock, flags);

	return IRQ_HANDLED;
}

void exynos_drm_dp_hpd_en(struct exynos_dp_subdev *dp)
{
	if (dp_reg_get_hpd_status(dp->id) && !dp->training_state)
		exynos_drm_dp_hpd_changed(dp, HPD_CHECK);
}

static int exynos_drm_dp_restart_stream(struct exynos_drm_dp *drm_dp,
					enum dp_state state);
static void exynos_drm_dp_link_bad(struct exynos_drm_dp *drm_dp);
static void exynos_dp_quiesce_sst(struct exynos_dp_subdev *dp);

static void exynos_drm_dp_hpd_plug_work(struct work_struct *work)
{
	struct delayed_work *delay_work =
		container_of(work, struct delayed_work, work);
	struct exynos_dp_subdev *dp =
		container_of(delay_work, struct exynos_dp_subdev, hpd_plug_work);
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dp->dev);

	if (!dp->oob_plugged || READ_ONCE(dp->suspended))
		return;

	exynos_drm_dp_hpd_changed(dp, HPD_PLUG);

	/*
	 * An output that is still on from before the unplug has lost its stream,
	 * and a modeset that came too early found no link to start one on, or
	 * none that is fast enough.
	 */
	if (dp->hpd_state == HPD_PLUG && dp->state == DP_STATE_LINKED) {
		int ret = exynos_drm_dp_restart_stream(drm_dp, DP_STATE_LINKED);

		if (ret || (dp->state == DP_STATE_LINKED &&
			    READ_ONCE(dp->stream_start_failures) >= DP_STREAM_START_RETRIES))
			exynos_drm_dp_link_bad(drm_dp);
	}
}

static void exynos_drm_dp_hpd_unplug_work(struct work_struct *work)
{
	struct delayed_work *delay_work =
		container_of(work, struct delayed_work, work);
	struct exynos_dp_subdev *dp =
		container_of(delay_work, struct exynos_dp_subdev, hpd_unplug_work);

	/* The next one can be another display, on another cable. */
	WRITE_ONCE(dp->good_lanes, 0);

	if (!dp->hpd_state) {
		dp_log_err(dp->dev, "HPD is low(%d)\n", dp->hpd_state);
		return;
	}

	exynos_drm_dp_hpd_changed(dp, HPD_UNPLUG);
}

/*
 * Start the stream over on a link that was trained again underneath it, or
 * start one that is missing. A modeset can have come in between, so this does
 * nothing if the link is not in @state any more. It fails if the link can no
 * longer carry the mode.
 */
static int exynos_drm_dp_restart_stream(struct exynos_drm_dp *drm_dp,
					enum dp_state state)
{
	struct drm_modeset_acquire_ctx ctx;
	int ret;

	DRM_MODESET_LOCK_ALL_BEGIN(drm_dp->drm_dev, ctx, 0, ret);
	if (drm_dp->subdev->state == state && drm_dp->connector->state->crtc)
		ret = drm_bridge_helper_reset_crtc(&drm_dp->bridge, &ctx);
	DRM_MODESET_LOCK_ALL_END(drm_dp->drm_dev, ctx, ret);
	if (ret)
		dp_log_err(drm_dp->dev, "cannot restart the stream, %d\n", ret);

	return ret;
}

/* Have userspace set a mode again, one that the link can carry. */
static void exynos_drm_dp_link_bad(struct exynos_drm_dp *drm_dp)
{
	mutex_lock(&drm_dp->drm_dev->mode_config.mutex);
	drm_connector_set_link_status_property(drm_dp->connector,
					       DRM_LINK_STATUS_BAD);
	mutex_unlock(&drm_dp->drm_dev->mode_config.mutex);

	if (drm_dp->subdev->detect)
		drm_dp->subdev->detect(drm_dp->dev);
}

/*
 * The wait doubles this often, from a second on: after each failed training,
 * and after each one that worked if the last one did not hold until the next
 * look.
 */
#define DP_RETRAIN_MAX_SHIFT	5

/* After so many the wait is long, and any sign of the sink ends it. */
#define DP_RETRAIN_LONG_WAIT	4

/* How often to look at the link while there is a picture */
#define DP_LINK_CHECK_SECS	2

/*
 * The sink has something to say, which on USB-C arrives as another Attention
 * with HPD still high. If it lost the signal, train again. Userspace is told
 * once when the link cannot be trained or can no longer carry the mode in use,
 * and once when it is back.
 *
 * Userspace answers with a probe, which gets here as well. So the next look at
 * the link is queued before that. It is also there after a training that
 * worked, so that a link that comes and goes is not followed at once, and less
 * often each time.
 */
static void exynos_dp_fec_check_work(struct work_struct *work)
{
	struct exynos_dp_subdev *dp =
		container_of(to_delayed_work(work), struct exynos_dp_subdev, fec_check_work);
	u8 status = 0, fec, dsc;
	int ret;

	mutex_lock(&dp->pwlock);
	/* A replacement stream may have queued its own check during a modeset. */
	if (dp->state != DP_STATE_ON || !READ_ONCE(dp->oob_plugged) ||
	    !dp->fec_enabled || delayed_work_pending(&dp->fec_check_work))
		goto unlock;

	ret = drm_dp_dpcd_read_byte(&dp->aux, DP_FEC_STATUS, &status);
	dp_log_info(dp->dev, "DP DSC FEC sink status: %#04x (AUX %d)\n", status, ret);
	if (ret || (status & DP_FEC_DECODE_EN_DETECTED) || !is_dsc_en(dp->id, 0))
		goto unlock;

	ret = drm_dp_dpcd_read_byte(&dp->aux, DP_FEC_CONFIGURATION, &fec);
	if (ret || !(fec & DP_FEC_READY))
		goto unlock;

	ret = drm_dp_dpcd_read_byte(&dp->aux, DP_DSC_ENABLE, &dsc);
	if (ret || !(dsc & DP_DECOMPRESSION_EN) || !READ_ONCE(dp->oob_plugged))
		goto unlock;

	/* Give the armed decoder one more FEC enable sequence with video off. */
	dp_log_info(dp->dev, "DP DSC FEC retry: re-arming the stream\n");
	dp_link_write_mask(dp->id, SST1_VIDEO_ENABLE, 0, VIDEO_EN);
	dp_reg_set_fec_function(dp->id, false);
	dp_link_write_mask(dp->id, SST1_PPS_SDP_CONTROL, 0, PPS_SDP_FRAME_SEND_ENABLE);
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_DSC_ENABLE, dsc & ~DP_DECOMPRESSION_EN);
	if (ret)
		dp_log_errl(dp->dev, "DP DSC FEC retry: decoder disable failed: %d\n", ret);

	usleep_range(1000, 2000);
	if (!READ_ONCE(dp->oob_plugged))
		goto unlock;

	dp_reg_set_fec_function(dp->id, true);
	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_DSC_ENABLE, dsc);
	if (ret)
		dp_log_errl(dp->dev, "DP DSC FEC retry: decoder re-enable failed: %d\n", ret);

	dp_reg_set_dsc_pps_sdp_control(dp->id, 0);
	dp_link_write_mask(dp->id, SST1_VIDEO_ENABLE, 1, VIDEO_EN);

	msleep(20);
	if (READ_ONCE(dp->oob_plugged)) {
		status = 0;
		ret = drm_dp_dpcd_read_byte(&dp->aux, DP_FEC_STATUS, &status);
		dp_log_info(dp->dev, "DP DSC FEC retry: sink status %#04x (AUX %d)\n",
			    status, ret);
	}

unlock:
	mutex_unlock(&dp->pwlock);
}

static void exynos_drm_dp_hpd_irq_work(struct work_struct *work)
{
	struct exynos_dp_subdev *dp =
		container_of(to_delayed_work(work), struct exynos_dp_subdev,
			     hpd_irq_work);
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dp->dev);
	bool failed = dp->failed_trainings;
	int ret, secs;

	/* An idle link is trained again when it is needed, not before. */
	if (!dp->oob_plugged || READ_ONCE(dp->suspended) ||
	    dp->state != DP_STATE_ON || dp->hpd_state != HPD_PLUG)
		return;

	/* After a failed training the stream has to start over in any case. */
	if (failed || exynos_drm_dp_check_dpcd_status(dp)) {
		dp_log_lt(dp, "signal lost, training again\n");
		mutex_lock(&dp->pwlock);
		if (!dp->oob_plugged || READ_ONCE(dp->suspended) ||
		    dp->state != DP_STATE_ON) {
			mutex_unlock(&dp->pwlock);
			return;
		}
		exynos_dp_quiesce_sst(dp);
		ret = exynos_drm_dp_link_training(dp);
		mutex_unlock(&dp->pwlock);
		/* It was called off, by an unplug or a suspend that comes next. */
		if (ret == -ENODEV)
			return;

		if (ret) {
			secs = 1 << min(dp->failed_trainings, DP_RETRAIN_MAX_SHIFT);
			dp->failed_trainings++;
		} else {
			secs = 1 << min(dp->lost_trainings, DP_RETRAIN_MAX_SHIFT);
			dp->lost_trainings++;
			if (failed)
				dp_log_info(dp->dev, "the link is back, %d lanes at %d Mbps\n",
					    dp->good_lanes,
					    drm_dp_bw_code_to_link_rate(dp->good_rate) / 100);
			dp->failed_trainings = 0;
		}
		mod_delayed_work(dp->dp_wq, &dp->hpd_irq_work, secs * HZ);

		if (!ret)
			ret = exynos_drm_dp_restart_stream(drm_dp, DP_STATE_ON);

		/* The first failure, and the end of a row of them. */
		if (ret && dp->failed_trainings <= 1)
			exynos_drm_dp_link_bad(drm_dp);
		else if (!ret && failed && dp->detect)
			dp->detect(dp->dev);
	} else {
		dp->lost_trainings = 0;
		/* Not every sink or dock says so when the signal gets lost. */
		queue_delayed_work(dp->dp_wq, &dp->hpd_irq_work,
				   DP_LINK_CHECK_SECS * HZ);
	}

	if (dp->mst_irq)
		dp->mst_irq(dp->dev);
}

static int exynos_drm_dp_init_resources(struct exynos_dp_subdev *dp, struct platform_device *pdev)
{
	struct resource *res;
	struct device *dev = dp->dev;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "link_base");
	if (res == NULL) {
		dp_log_err(dev, "failed to find dp link memory resource for dp\n");
		return -EINVAL;
	}
	dp->regs.link_addr = devm_ioremap_resource(dp->dev, res);

	if (IS_ERR(dp->regs.link_addr)) {
		dp_log_err(dev, "failed to remap io region\n");
		return PTR_ERR(dp->regs.link_addr);
	}

	/*
	 * Optional. The dp_phy_* register layer here is the Samsung DP PHY
	 * (CMN_REG/TRSV_REG); gs301 pairs this link with a Synopsys combo PHY
	 * whose registers look nothing like it and which phy-exynos5-usbdrd
	 * owns. Left unmapped there, which makes every dp_phy_* access a
	 * no-op, and the PHY is driven through phy_power_on() instead.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy_base");
	if (res) {
		dp->regs.phy_addr = devm_ioremap_resource(dp->dev, res);

		if (IS_ERR(dp->regs.phy_addr)) {
			dp_log_err(dev, "failed to remap io region\n");
			return PTR_ERR(dp->regs.phy_addr);
		}
	}

	dp_regs_desc_init(dp->id, &dp->regs);

	return 0;
}

static ssize_t dump_sfr_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);

	exynos_drm_dp_dump_sfr(dp->subdev);

	return 0;
}

static DEVICE_ATTR_RO(dump_sfr);

static ssize_t exynos_drm_dp_show_link_lane(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int rc;

	rc = sprintf(buf, "%d\n", dp->lt_info.max_link_lane);

	return rc;
}

static ssize_t exynos_drm_dp_store_link_lane(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t len)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int rc;

	rc = kstrtou8(buf, 0, &dp->lt_info.max_link_lane);
	if (rc < 0)
		return rc;

	return len;
}

static DEVICE_ATTR(link_lane, 0644,
		exynos_drm_dp_show_link_lane, exynos_drm_dp_store_link_lane);

static ssize_t exynos_drm_dp_show_hpd_irq(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int np;

	np = sprintf(buf, "debug_hpd_irq = %d\n", dp->dp_debug.debug_hpd_irq);
	np += sprintf(buf + np, "0: normal_op\n");
	np += sprintf(buf + np, "1: forced occur HPD_IRQ with Link_training\n");
	return np;
}

static ssize_t exynos_drm_dp_store_hpd_irq(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t len)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int ret;

	if (dp->hpd_state == HPD_UNPLUG) {
		dp_log_err(dp->dev, "hpd state unplug\n");
		return -EACCES;
	}

	ret = kstrtobool(buf, &dp->dp_debug.debug_hpd_irq);
	if (ret)
		return ret;

	queue_delayed_work(dp->dp_wq, &dp->hpd_irq_work, 0);

	return len;
}

static DEVICE_ATTR(debug_hpd_irq, 0644,
		exynos_drm_dp_show_hpd_irq, exynos_drm_dp_store_hpd_irq);

static ssize_t exynos_drm_dp_show_set_lt(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int np;

	np  = sprintf(buf, "debug_lt = %d\n", dp->dp_debug.debug_lt);
	np += sprintf(buf + np, "0: normal_op\n");
	np += sprintf(buf + np, "1: link_training - dpcd_read fail\n");
	np += sprintf(buf + np, "2: link_training - EQ and CR fail, fixed BW by DP_Rx\n");
	np += sprintf(buf + np, "3: link_training - EQ and CR fail, Try Step Down BW\n");
	np += sprintf(buf + np, "4: link_training - Start Bandwidth one-step Lower from DP_Rx\n");
	np += sprintf(buf + np, "\t\t  (eq : DP_Rx(DPCD = 8.1Gbps) -> Start BW 5.4Gbps)\n");
	np += sprintf(buf + np, "5: link_training - No Stepdown BW from DP_Rx\n");
	return np;
}

static ssize_t exynos_drm_dp_store_set_lt(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t len)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	int ret;

	if (dp->hpd_state == HPD_UNPLUG) {
		dp_log_err(dp->dev, "hpd state unplug\n");
		return -EACCES;
	}

	ret = kstrtou32(buf, 0, &dp->dp_debug.debug_lt);
	if (ret)
		return ret;

	return len;
}

static DEVICE_ATTR(debug_lt, 0644,
		exynos_drm_dp_show_set_lt, exynos_drm_dp_store_set_lt);

static ssize_t sysfs_show_bist_mode(struct device *dev,
				      struct device_attribute *attr, char *buf)
{

	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;

	return sprintf(buf, "%#x(0x01.Color 0x11.Gray 0x21.Moving 0x31.PRBS)\n",
			dp->bist_use);
}

static int bist_mode_set_config(struct exynos_drm_dp *drm_dp)
{
	struct drm_connector *connector = drm_dp->connector;
	const struct drm_connector_helper_funcs *funcs
				= connector->helper_private;
	struct drm_display_mode *mode;
	struct list_head *modes;
	struct exynos_dp_video_info vi;

	mutex_lock(&connector->dev->mode_config.mutex);

	/* Get a list_head with modes */
	modes = list_empty(&connector->probed_modes) ?
			&connector->modes : &connector->probed_modes;
	if (list_empty(modes)) {
		/* Get a probed_modes via get_modes */
		if (funcs && funcs->get_modes)
			funcs->get_modes(connector);
		modes = &connector->probed_modes;
	}

	list_for_each_entry(mode, modes, head)
		if (mode->type & DRM_MODE_TYPE_PREFERRED)
			break;

	mutex_unlock(&connector->dev->mode_config.mutex);

	exynos_drm_dp_to_videoinfo(drm_dp->encoder, mode, &vi);

	exynos_drm_dp_videomode_set(drm_dp->subdev, &vi, DP_SST_1);

	return 0;
}

static ssize_t sysfs_store_bist_mode(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t len)
{
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *dp = drm_dp->subdev;
	u8 used = dp->bist_use;
	int rc;

	rc = kstrtou32(buf, 0, &dp->bist_use);
	if (rc < 0)
		return rc;

	/* already disabled */
	if (!used && !dp->bist_use)
		return len;

	exynos_drm_dp_hpd_en(dp);
	if (dp->hpd_state == HPD_UNPLUG) {
		dp_log_err(dp->dev, "hpd state unplug\n");
		return -EACCES;
	}

	/* Disable used sst setting */
	if (used)
		exynos_drm_dp_stream_disable(dp, DP_SST_1);

	dp->bist_type = dp->bist_use >> DP_SST_4;

	if (dp->bist_use) {
		if (bist_mode_set_config(drm_dp) < 0)
			return -EINVAL;

		exynos_drm_dp_stream_enable(dp, DP_SST_1);
	} else {
		/*
		 * BIST_EN and the forced stream-valid outlive the stream: nothing
		 * else clears them, and with them set the DP keeps generating bars
		 * and ignores DECON's frame start.
		 */
		dp_reg_set_video_bist_mode(dp->id, DP_SST_1 - 1, 0);
		if (dp->state == DP_STATE_ON) {
			/* the compositor's mode, not the preferred one BIST used */
			exynos_drm_dp_mode_set(drm_dp->encoder, &drm_dp->cur_mode,
					       &drm_dp->cur_mode);
			exynos_drm_dp_stream_enable(dp, DP_SST_1);
		}
	}

	dp_log_info(dp->dev, "DP_SST_1 %s w/ bist_type(%#x)\n",
			dp->bist_use ? "on" : "off", dp->bist_type);
	return len;
}

static DEVICE_ATTR(bist_mode, 0644,
		sysfs_show_bist_mode, sysfs_store_bist_mode);

/* Takes effect when the link starts, which the hotplug event comes after. */
static int exynos_drm_dp_orien_sw_set(struct typec_switch_dev *sw,
				      enum typec_orientation orientation)
{
	struct exynos_dp_subdev *dp = typec_switch_get_drvdata(sw);

	WRITE_ONCE(dp->orientation, orientation);

	return 0;
}

static void exynos_drm_dp_orien_sw_unregister(void *data)
{
	typec_switch_unregister(data);
}

static int exynos_drm_dp_orien_sw_register(struct exynos_dp_subdev *dp)
{
	struct typec_switch_desc desc = {
		.fwnode = dev_fwnode(dp->dev),
		.set = exynos_drm_dp_orien_sw_set,
		.drvdata = dp,
	};

	if (!device_property_present(dp->dev, "orientation-switch"))
		return 0;

	dp->sw = typec_switch_register(dp->dev, &desc);
	if (IS_ERR(dp->sw))
		return dev_err_probe(dp->dev, PTR_ERR(dp->sw),
				     "cannot register the orientation switch\n");

	return devm_add_action_or_reset(dp->dev,
					exynos_drm_dp_orien_sw_unregister,
					dp->sw);
}

/*** Exposed functions for exynos_drm_dp ***/
static int exynos_drm_dp_subdev_probe(u32 id, struct device *dev,
		struct drm_device *drm_dev, struct exynos_dp_subdev **subdev)
{
	struct platform_device *pdev = to_platform_device(dev);
	struct exynos_dp_subdev *dp = NULL;
	const struct dp_dev_data *match;
	int ret = 0;

	dp = devm_kzalloc(dev, sizeof(struct exynos_dp_subdev), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;

	match = of_device_get_match_data(dev);
	if (!match) {
		dp_log_err(dev, "Failed to get match data\n");
		ret = -ENODEV;
		goto err_devm_alloc;
	}
	dp->version = match->version;

	dp->dev = &pdev->dev;
	dp->drm_dev = drm_dev;
	*subdev = dp;
	dp->id = id;
	dp->state = DP_STATE_OFF;
	dp->training_state = false;

	ret = exynos_drm_dp_init_resources(dp, pdev);
	if (ret)
		goto err_devm_alloc;

	dp->phy = devm_phy_get(dp->dev, "dp_phy");
	if (IS_ERR(dp->phy)) {
		dp_log_err(dev, "failed to get dp phy\n");
		dp->phy = NULL;
		ret = -EPROBE_DEFER;
		goto err_devm_alloc;
	}

	spin_lock_init(&dp->slock);

	dp->irq = platform_get_irq(pdev, 0);
	if (dp->irq < 0) {
		dp_log_err(dev, "failed to request dp irq resource\n");
		ret = dp->irq;
		goto err_devm_alloc;
	}

	irq_set_status_flags(dp->irq, IRQ_NOAUTOEN);
	ret = devm_request_threaded_irq(dp->dev, dp->irq, NULL,
					exynos_drm_dp_irq, IRQF_ONESHOT,
					dev_name(dp->dev), dp);
	if (ret) {
		dp_log_err(dev, "failed to request dp irq\n");
		goto err_devm_alloc;
	}

	dp->dp_wq = create_singlethread_workqueue(dev_name(&pdev->dev));
	if (!dp->dp_wq) {
		dp_log_err(dev, "create dp_wq failed.\n");
		goto err_devm_alloc;
	}

	dp->lt_info.max_link_lane = MAX_LANE_CNT;
	dp->dp_debug.debug_hpd_irq = 0;
	dp->dp_debug.debug_lt = DEBUG_LT_NORMAL;

	INIT_DELAYED_WORK(&dp->hpd_plug_work, exynos_drm_dp_hpd_plug_work);
	INIT_DELAYED_WORK(&dp->hpd_unplug_work, exynos_drm_dp_hpd_unplug_work);
	INIT_DELAYED_WORK(&dp->hpd_irq_work, exynos_drm_dp_hpd_irq_work);
	INIT_DELAYED_WORK(&dp->fec_check_work, exynos_dp_fec_check_work);
	INIT_LIST_HEAD(&dp->mst_list);
	mutex_init(&dp->lock);
	mutex_init(&dp->pwlock);

	ret = exynos_drm_dp_orien_sw_register(dp);
	if (ret)
		goto err_devm_alloc;

	dp_log_info(dev, "is successfully\n");
	return ret;

err_devm_alloc:
	dp_log_err(dev, "Failed to alloc err(%d)\n", ret);
	devm_kfree(dev, dp);
	return ret;
}

/* H/W goes to stop or reset state when OS restarting during h/w operation */
static void exynos_drm_dp_reset(struct exynos_dp_subdev *dp)
{
	int i;

	for (i = DP_SST_1; i <= DP_SST_MAX; i++)
		dp_reg_stop(dp->id, i);
}

static void exynos_drm_dp_mst_pre_disable(struct exynos_dp_subdev *dp,
		dp_sst_idx_t sst_idx)
{
	struct device *dev = dp->dev;
	struct dp_mst_config *cfg, *tmp_cfg;
	u32 start_slot = MST_SLOT_INIT_NUM, del_num_slot;
	bool find = false;
	bool hpd_en = (dp->hpd_state == HPD_UNPLUG) ? false : true;

	if (list_empty(&dp->mst_list))
		return;

	/* 1. find list that has sst_idx and rewrite for new timeslot */
	list_for_each_entry_safe(cfg, tmp_cfg, &dp->mst_list, list) {
		if (cfg->sst_id == sst_idx) {
			del_num_slot = cfg->num_slots;
			list_del(&cfg->list);
			kfree(cfg);
			find = true;
			continue;
		}
		if (find && hpd_en)
			dp_reg_set_vcpi_timeslot(dp->id, cfg->sst_id,
						start_slot, cfg->num_slots);
		start_slot += cfg->num_slots;
	}

	if (!hpd_en)
		return;

	/* 2. delete of vc timeslot */
	if (find)
		dp_reg_set_vcpi_timeslot(dp->id, 0, start_slot, del_num_slot);
	else
		dp_log_err(dev, "failed to delete payload of SST%d\n", sst_idx);

	/* 3. wait for generating ACT sequence */
	dp_reg_wait_for_vcpi_update(dp->id);
}

static void exynos_drm_dp_dt_to_dp_video_info(struct exynos_dp_video_info *vi,
		struct dp_video_info *dp_video_info)
{
	struct videomode *vm = &vi->vm;

	dp_video_info->vm.pixelclock = vm->pixelclock;
	dp_video_info->vm.hfront_porch = vm->hfront_porch;
	dp_video_info->vm.hactive = vm->hactive;
	dp_video_info->vm.hback_porch = vm->hback_porch;
	dp_video_info->vm.hsync_len = vm->hsync_len;

	dp_video_info->vm.vfront_porch = vm->vfront_porch;
	dp_video_info->vm.vactive = vm->vactive;
	dp_video_info->vm.vback_porch = vm->vback_porch;
	dp_video_info->vm.vsync_len = vm->vsync_len;

	dp_video_info->vm.hsync_pol = vi->hsync_pol;
	dp_video_info->vm.vsync_pol = vi->vsync_pol;

	dp_video_info->bpc = vi->bpc;
	dp_video_info->sst_id = vi->sst_id;
	dp_video_info->dyn_range = vi->dyn_range;
}

/* DSC */
static int exynos_drm_dp_dsc_set(struct exynos_dp_subdev *dp,
		struct exynos_dp_video_info *vi,
		struct dp_video_info *dp_vi)
{
	dp_vi->dsc.enable = false;
	if (!drm_dp_sink_supports_dsc(dp->dsc_dpcd))
		return vi->dsc.enable && exynos_dp_uses_atomic_stream_config() ?
			-ENOLINK : 0;

	dp_vi->dsc.enable = vi->dsc.enable;
	if (vi->dsc.enable) {
		int ret;

		dp_vi->dsc.slice_count = vi->dsc.slice_count;
		dp_vi->dsc.chunk_size = vi->dsc.chunk_size;
		memcpy(dp_vi->dsc.pps, &vi->dsc.pps, sizeof(dp_vi->dsc.pps));
		ret = drm_dp_dpcd_writeb(&dp->aux, DP_DSC_ENABLE, DP_DECOMPRESSION_EN);
		if (exynos_dp_uses_atomic_stream_config() && ret != 1)
			return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static void exynos_drm_dp_dsc_unset(struct exynos_dp_subdev *dp,
		struct exynos_dp_video_info *vi)
{
	bool was_enabled = vi->dsc.enable;

	vi->dsc.enable = false;
	if (exynos_dp_uses_atomic_stream_config() && !exynos_dp_mst_cap(dp)) {
		if (was_enabled && READ_ONCE(dp->oob_plugged))
			drm_dp_dpcd_write_byte(&dp->aux, DP_DSC_ENABLE, 0);
		return;
	}
	if (drm_dp_sink_supports_dsc(dp->dsc_dpcd))
		drm_dp_dpcd_writeb(&dp->aux, DP_DSC_ENABLE, 0);
}

static int exynos_dp_prepare_stream_fec(struct exynos_dp_subdev *dp)
{
	int ret;

	ret = drm_dp_dpcd_write_byte(&dp->aux, DP_FEC_STATUS,
				     DP_FEC_DECODE_EN_DETECTED | DP_FEC_DECODE_DIS_DETECTED);
	if (ret)
		return ret;

	return drm_dp_dpcd_write_byte(&dp->aux, DP_FEC_CONFIGURATION, DP_FEC_READY);
}

static void exynos_dp_stop_stream_fec(struct exynos_dp_subdev *dp, bool connected)
{
	if (!READ_ONCE(dp->fec_enabled))
		return;

	cancel_delayed_work(&dp->fec_check_work);
	dp_reg_set_fec_function(dp->id, false);
	dp_reg_set_dsc_fec(dp->id, false);
	if (connected)
		drm_dp_dpcd_write_byte(&dp->aux, DP_FEC_CONFIGURATION, 0);
	WRITE_ONCE(dp->fec_enabled, false);
	dp_log_info(dp->dev, "DP DSC FEC disabled\n");
}

static void exynos_dp_quiesce_sst(struct exynos_dp_subdev *dp)
{
	if (dp->state != DP_STATE_ON || !exynos_dp_uses_atomic_stream_config() ||
	    exynos_dp_mst_cap(dp))
		return;

	/* No AUX or vblank wait: the sink may already be unreachable. */
	dp_reg_stop_stream(dp->id, 0, false);
	dp_reg_set_hdr_infoframe(dp->id, 0, NULL);
	dp_link_write_mask(dp->id, SST1_VSC_SDP_CONTROL_1,
			   0, VSC_SDP_FRAME_SEND_ENABLE);
	exynos_dp_stop_stream_fec(dp, false);
}

int exynos_drm_dp_stream_enable(struct exynos_dp_subdev *dp, dp_sst_idx_t sst_idx)
{
	struct device *dev = dp->dev;
	struct exynos_dp_video_info *vi;
	struct dp_video_info dp_video_info;
	bool use_fec;
	int ret;

	if (!dp->hpd_state)
		dp_log_err(dev, "HPD is low(%d)\n", dp->hpd_state);

	/* Set default sst_idx */
	if (sst_idx == DP_SST_UNKNOWN) {
		dp_log_err(dp->dev, "sst idx is unknown\n");
		return -EINVAL;
	}

	vi = &dp->vi[sst_idx - 1];

	exynos_drm_dp_dt_to_dp_video_info(vi, &dp_video_info);

	dp_log_info(dev, "SST%d cur_video = %dx%d-%dHz(%dbpc) in displayport_enable!!!\n",
			vi->sst_id + 1, vi->vm.hactive, vi->vm.vactive, vi->vrefresh, vi->bpc);

	use_fec = exynos_dp_uses_atomic_stream_config() && vi->dsc.enable;
	if (use_fec && (!READ_ONCE(dp->oob_plugged) ||
			!drm_dp_sink_supports_fec(dp->fec_capable)))
		return -ENOLINK;
	ret = exynos_drm_dp_dsc_set(dp, vi, &dp_video_info);
	if (ret) {
		dp_log_errl(dev, "Sink rejected DSC decompression enable: %d\n", ret);
		goto err_fec;
	}

	if (use_fec) {
		ret = exynos_dp_prepare_stream_fec(dp);
		if (ret) {
			dp_log_errl(dev, "DP DSC FEC preparation failed: %d\n", ret);
			goto err_fec;
		}

		ret = exynos_drm_dp_retrain_for_fec(dp);
		if (ret) {
			dp_log_errl(dev, "DP DSC FEC retrain failed: %d\n", ret);
			goto err_fec;
		}

		dp_log_info(dev, "DP DSC FEC retrain complete\n");
		/* Allow at least 1000 link symbols after training. */
		udelay(7);
		dp_reg_set_fec_function(dp->id, true);
		WRITE_ONCE(dp->fec_enabled, true);
		dp_log_info(dev, "DP DSC FEC enabled after training\n");


	}

	if (dp->bist_use)
		dp_reg_set_bist_video_config(dp->id, dp_video_info, dp->bist_type);
	else
		dp_reg_set_video_config(dp->id, dp_video_info);

	if (vi->avi_len)
		dp_reg_send_avi_infoframe(dp->id, vi->sst_id, vi->avi_data,
					  vi->avi_len);
	if (of_machine_is_compatible("google,gs401")) {
		if (vi->native_vsc)
			dp_reg_set_bt2020_vsc(dp->id, vi);
		dp_reg_set_hdr_infoframe(dp->id, vi->sst_id,
					 vi->hdr_enabled ? vi->hdr_data : NULL);
	}
	dp_reg_send_spd_infoframe(dp->id, vi->sst_id);

	dp_reg_start(dp->id, vi->sst_id);

	exynos_drm_dp_set_normal_data(dp);
	if (use_fec)
		mod_delayed_work(dp->dp_wq, &dp->fec_check_work, msecs_to_jiffies(32));

	return 0;

err_fec:
	dp_reg_set_fec_function(dp->id, false);
	dp_reg_set_dsc_fec(dp->id, false);
	if (READ_ONCE(dp->oob_plugged)) {
		drm_dp_dpcd_write_byte(&dp->aux, DP_DSC_ENABLE, 0);
		drm_dp_dpcd_write_byte(&dp->aux, DP_FEC_CONFIGURATION, 0);
	}
	return ret;
}

void exynos_drm_dp_stream_disable(struct exynos_dp_subdev *dp, dp_sst_idx_t sst_idx)
{
	struct device *dev = dp->dev;
	struct exynos_dp_video_info *vi;

	dp_log_info(dev, "+, state: %d, SST%d\n", dp->state, sst_idx);

	/* Set default sst_idx */
	if (sst_idx == DP_SST_UNKNOWN) {
		dp_log_err(dp->dev, "sst idx is unknown\n");
		return;
	}

	vi = &dp->vi[sst_idx - 1];

	exynos_drm_dp_mst_pre_disable(dp, sst_idx);

	if (vi->native_vsc)
		dp_link_write_mask(dp->id, SST1_VSC_SDP_CONTROL_1 + 0x1000 * vi->sst_id,
				   0, VSC_SDP_FRAME_SEND_ENABLE);
	if (vi->hdr_enabled)
		dp_reg_set_hdr_infoframe(dp->id, vi->sst_id, NULL);

	dp_reg_stop(dp->id, vi->sst_id);
	exynos_drm_dp_dsc_unset(dp, vi);
	exynos_dp_stop_stream_fec(dp, READ_ONCE(dp->oob_plugged));

	dp_log_info(dev, "-, state: %d, SST%d\n", dp->state, sst_idx);
}

/**
 * @cnotice
 * @prdcode
 * @unit_name{Exynos_dp_drv}
 * @purpose Trigering of DP work
 * @logic Operation the DP according to the DP and HPD status
 * @params
 * @param{in, dp, struct* ::exynos_dp_subdev, None}
 * @endparam
 * @retval{dp->hpd_state, bool, None, [false:true], None}
 */
bool exynos_drm_dp_is_hpd_connected(struct exynos_dp_subdev *dp)
{
	int old_hpd = dp->hpd_state;

	mutex_lock(&dp->lock);
	if (dp_reg_get_hpd_status(dp->id)) {
		mutex_unlock(&dp->lock);
		if (dp->state == DP_STATE_LINKED)
			exynos_drm_dp_hpd_en(dp);
	} else {
		mutex_unlock(&dp->lock);
		dp->hpd_state = HPD_UNPLUG;
	}

	if (old_hpd != dp->hpd_state)
		dp_log_info(dp->dev, "DP%d hpd = %d\n", dp->id, dp->hpd_state);

	return dp->hpd_state & HPD_PLUG;
}

void exynos_drm_dp_videomode_set(struct exynos_dp_subdev *dp,
		struct exynos_dp_video_info *vi, dp_sst_idx_t sst_idx)
{
	struct exynos_dp_video_info *cur_vi;

	/* Set default sst_idx */
	if (sst_idx == DP_SST_UNKNOWN) {
		dp_log_err(dp->dev, "sst idx is unknown\n");
		return;
	}

	cur_vi = &dp->vi[sst_idx - 1];

	cur_vi->sst_id = sst_idx - 1;
	cur_vi->dyn_range = vi->dyn_range;
	cur_vi->bpc = vi->bpc;
	cur_vi->vrefresh = vi->vrefresh;
	cur_vi->hsync_pol = vi->hsync_pol;
	cur_vi->vsync_pol = vi->vsync_pol;
	memcpy(&cur_vi->vm, &vi->vm, sizeof(struct videomode));
	cur_vi->hdr_enabled = vi->hdr_enabled;
	cur_vi->native_vsc = vi->native_vsc;
	memcpy(cur_vi->hdr_data, vi->hdr_data, sizeof(cur_vi->hdr_data));
	cur_vi->avi_len = vi->avi_len;
	memcpy(cur_vi->avi_data, vi->avi_data, sizeof(vi->avi_data));

	/* DSC */
	cur_vi->dsc.enable = vi->dsc.enable;
	if (vi->dsc.enable) {
		cur_vi->dsc.slice_count = vi->dsc.slice_count;
		cur_vi->dsc.chunk_size = vi->dsc.chunk_size;
		memcpy(&cur_vi->dsc.pps, &vi->dsc.pps, sizeof(vi->dsc.pps));
	}
}

static int exynos_drm_dp_start(struct exynos_dp_subdev *dp)
{
	struct device *dev = dp->dev;
	int ret = 0;

	dp_log_info(dev, "+, state: %d\n", dp->state);

	if (!dp->oob_plugged) {
		dp_log_info(dev, "DP(%d) has no sink attached\n", dp->id);
		return 0;
	}

	if (dp->state == DP_STATE_LINKED) {
		dp_log_info(dev, "DP(%d), state : %d\n", dp->id, dp->state);
		return 0;
	}
	mutex_lock(&dp->pwlock);

	ret = phy_set_mode(dp->phy, PHY_MODE_DP);
	if (ret < 0) {
		dp_log_err(dev, "cannot put the phy in DP mode, %d\n", ret);
		mutex_unlock(&dp->pwlock);
		return ret;
	}
	ret = phy_power_on(dp->phy);
	if (ret < 0) {
		dp_log_err(dev, "cannot enable DP_PHY[%d], %d\n", dp->id, ret);
		mutex_unlock(&dp->pwlock);
		return ret;
	}

	dp_reg_sw_reset(dp->id);
	dp_reg_set_oscclk_qch_func_en(dp->id, 1);
	dp_reg_set_osc_clk_div(dp->id, dp->osc_mhz);
	dp_reg_set_txclk(dp->id, false);
	dp_reg_init(dp->id);
	dp_reg_set_aux_pn_inv(dp->id,
			      dp->orientation == TYPEC_ORIENTATION_REVERSE);
	/* the soft reset wipes SYSTEM_HPD_CONTROL, so re-assert the force */
	dp_reg_set_hpd_force(dp->id, dp->oob_plugged);

	dp_reg_set_hpd_interrupt(dp->id, 1);

	dp->training_state = false;

	enable_irq(dp->irq);

	dp->state = DP_STATE_LINKED;

	mutex_unlock(&dp->pwlock);

	dp_log_info(dev, "-, state: %d\n", dp->state);

	return ret;
}

/*
 * Give the lanes back. Without this the link stays on the PHY's TX clock with
 * the data path enabled and the PHY still holding the lanes, so the TCA never
 * sees them released and the next Type-C connect cannot be muxed at all.
 * Mirrors the vendor's dp_hw_deinit().
 */
static void exynos_drm_dp_stop(struct exynos_dp_subdev *dp)
{
	struct device *dev = dp->dev;

	mutex_lock(&dp->pwlock);

	/* ON is a live stream: an unplug mid-stream still has to park the link */
	if (dp->state == DP_STATE_OFF) {
		mutex_unlock(&dp->pwlock);
		return;
	}

	dp_log_info(dev, "+, state: %d\n", dp->state);

	exynos_drm_dp_audio_stream_off(dev_get_drvdata(dev));

	disable_irq(dp->irq);
	cancel_delayed_work(&dp->fec_check_work);
	exynos_dp_quiesce_sst(dp);


	dp_reg_set_snps_tx_data_en(dp->id, 0);
	dp_reg_set_snps_tx_clk(dp->id, 0);
	dp_reg_deinit(dp->id);
	dp_reg_set_txclk(dp->id, false);
	dp_reg_set_oscclk_qch_func_en(dp->id, 0);

	/* parks the lanes and re-asserts DPALT_DISABLE_ACK for the TCA */
	phy_set_mode(dp->phy, PHY_MODE_INVALID);
	phy_power_off(dp->phy);

	dp->state = DP_STATE_OFF;
	dp->training_state = false;

	mutex_unlock(&dp->pwlock);
}

/*
 * Functions below are from exynos_dp_drv.c.
 * It would be refactored more later.
 */
uint32_t exynos_drm_dp_find_possible_crtc(struct exynos_drm_dp *dp, int sst_idx)
{
	int possible_crtcs = 0;
	struct device_node *dp_node = dp->dev->of_node;
	struct device_node *endp, *remote_port;

	endp = of_graph_get_endpoint_by_regs(dp_node, 0, sst_idx);
	if (endp) {
		remote_port = of_graph_get_remote_port(endp);
		possible_crtcs = drm_of_crtc_port_mask(dp->drm_dev, remote_port);
		of_node_put(remote_port);
	}

	of_node_put(endp);

	return possible_crtcs;
}

dp_sst_idx_t exynos_drm_dp_get_sst_idx(struct drm_encoder *encoder)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct drm_crtc *crtc = encoder->crtc;
	struct device_node *dp_node = dp->dev->of_node;
	struct device_node *endp, *crtc_node;
	struct of_endpoint of_endpoint;

	for_each_endpoint_of_node(dp_node, endp) {
		crtc_node = of_graph_get_remote_port(endp);
		if (crtc->port == crtc_node) {
			of_node_put(crtc_node);
			goto out;
		}
		of_node_put(crtc_node);
	}
out:
	of_graph_parse_endpoint(endp, &of_endpoint);
	of_node_put(endp);
	return of_endpoint.id;
}

/* DSC */
static bool exynos_drm_dp_supports_dsc(struct exynos_drm_dp *dp)
{
	struct exynos_dp_subdev *subdev = dp->subdev;

	/* This version returns true regardless of FEC capability */
	return !exynos_dp_uses_atomic_stream_config() &&
	       drm_dp_sink_supports_dsc(subdev->dsc_dpcd);
}

#define MAX_SOURCE_SLICE_COUNT		4
#define INVALID_SOURCE_SLICE_COUNT	3
static u8 exynos_drm_dsc_get_slice_count(struct exynos_drm_dp *dp,
		struct drm_dsc_config *dsc_cfg)
{
	struct exynos_dp_subdev *subdev = dp->subdev;
	u32 max_slice_width;
	u8 max_slice_count, source_slice_count;

	max_slice_width = drm_dp_dsc_sink_max_slice_width(subdev->dsc_dpcd);
	if (max_slice_width < DP_DSC_MIN_SLICE_WIDTH_VALUE) {
		dp_log_info(dp->dev, "max_slice_width %d is out of range\n",
				max_slice_width);
		return 0;
	}

	max_slice_count =
		drm_dp_dsc_sink_max_slice_count(subdev->dsc_dpcd, false);


	/* FIXME: divide by 2 to use 4-slice in UHD picture */
	source_slice_count = min_t(u8, MAX_SOURCE_SLICE_COUNT,
				DIV_ROUND_UP(dsc_cfg->pic_width,
					     max_slice_width / 2));

	if (source_slice_count == INVALID_SOURCE_SLICE_COUNT)
		source_slice_count = MAX_SOURCE_SLICE_COUNT;

	dp_log_kms(dp->dev, "max_slice_width %d count %d, src_slice_count %d\n",
			max_slice_width, max_slice_count, source_slice_count);

	return min_t(u8, source_slice_count, max_slice_count);
}

#define MIN_SOURCE_SLICE_HEIGHT	8
static u16 exynos_drm_dsc_get_slice_height(struct exynos_drm_dp *dp,
		struct drm_dsc_config *dsc_cfg)
{
	struct device *dev = dp->dev;
	u16 slice_height;

	if (dsc_cfg->pic_height <= 0) {
		dp_log_info(dev, "invalid pic_height\n");
		return 0;
	}

	/*
	 * Guideline for slice_height
	 * must be an integral divisor of picture height
	 * slice_height * slice_width >=  15,000 pixels
	 * slice_height * slice_width <= 100,000 pixels
	 */
	if (dsc_cfg->pic_height % 16 == 0)
		slice_height = dsc_cfg->pic_height / 16;
	if (dsc_cfg->pic_height % 10 == 0)
		slice_height = dsc_cfg->pic_height / 10;
	else
		slice_height = dsc_cfg->pic_height / 4;

	return max_t(u16, slice_height, MIN_SOURCE_SLICE_HEIGHT);
}

static int exynos_drm_dp_dsc_compute(struct drm_encoder *encoder,
		struct exynos_dp_video_info *vi,
		dp_sst_idx_t sst_idx)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct exynos_dp_subdev *subdev = dp->subdev;
	u8 *dsc_dpcd = subdev->dsc_dpcd;
	struct drm_dsc_picture_parameter_set *pps;
	struct drm_dsc_config dsc_cfg;

	/* Initialize */
	memset(&dsc_cfg, 0x0, sizeof(dsc_cfg));

	dsc_cfg.dsc_version_major =
		(dsc_dpcd[DP_DSC_REV - DP_DSC_SUPPORT] &
		 DP_DSC_MAJOR_MASK) >> DP_DSC_MAJOR_SHIFT;
	dsc_cfg.dsc_version_minor =
		(dsc_dpcd[DP_DSC_REV - DP_DSC_SUPPORT] &
		 DP_DSC_MINOR_MASK) >> DP_DSC_MINOR_SHIFT;

	dsc_cfg.line_buf_depth =
		drm_dp_dsc_sink_line_buf_depth(dsc_dpcd);
	dsc_cfg.convert_rgb =
		dsc_dpcd[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT]
			& DP_DSC_RGB;
	dsc_cfg.simple_422 =
		dsc_dpcd[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT]
			& DP_DSC_YCbCr422_Simple;
	dsc_cfg.native_420 =
		dsc_dpcd[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT]
			& DP_DSC_YCbCr420_Native;
	dsc_cfg.native_422 =
		dsc_dpcd[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT]
			& DP_DSC_YCbCr422_Native;
	dsc_cfg.block_pred_enable =
		dsc_dpcd[DP_DSC_BLK_PREDICTION_SUPPORT - DP_DSC_SUPPORT]
			& DP_DSC_BLK_PREDICTION_IS_SUPPORTED;

	dsc_cfg.vbr_enable = false;
	dsc_cfg.pic_width = vi->vm.hactive;
	dsc_cfg.pic_height = vi->vm.vactive;
	dsc_cfg.bits_per_component = vi->bpc;

	/* TODO: This version only covers case of "BPC == BPP/3". */
	/* Compressed BPP format is multiply by 16 */
	dsc_cfg.bits_per_pixel = vi->bpc << 4;

	dsc_cfg.slice_count = exynos_drm_dsc_get_slice_count(dp, &dsc_cfg);
	if (dsc_cfg.slice_count == 0) {
		dp_log_info(dp->dev, "slice_count is invalid\n");
		return -EINVAL;
	}

	dsc_cfg.slice_height = exynos_drm_dsc_get_slice_height(dp, &dsc_cfg);

	dsc_cfg.slice_width =
		DIV_ROUND_UP(dsc_cfg.pic_width, dsc_cfg.slice_count);

	vi->dsc.slice_count = dsc_cfg.slice_count;
	vi->dsc.chunk_size = dsc_cfg.slice_chunk_size;

	pps = &vi->dsc.pps;
	drm_dsc_pps_payload_pack(pps, &dsc_cfg);

	return 0;
}

bool exynos_drm_dp_dsc_enable(struct drm_encoder *encoder,
		struct exynos_dp_video_info *vi, dp_sst_idx_t sst_idx)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);

	if (!vi)
		return false;

	if (!exynos_drm_dp_supports_dsc(dp))
		return false;

	if (exynos_drm_dp_dsc_compute(encoder, vi, sst_idx) < 0)
		return false;

	return true;
}

void exynos_drm_dp_dsc_disable(struct drm_encoder *encoder,  dp_sst_idx_t sst_idx)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);

	/* Set default sst_idx */
	if (sst_idx == DP_SST_UNKNOWN) {
		dp_log_err(dp->dev, "sst idx is unknown\n");
		return;
	}
}

static bool exynos_drm_dp_mode_fits(struct exynos_dp_subdev *dp,
				   const struct drm_display_mode *mode,
				   unsigned int bpc);

static void exynos_drm_dp_enable(struct drm_encoder *encoder)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct exynos_dp_subdev *subdev = dp->subdev;
	struct device *dev = dp->dev;
	dp_sst_idx_t sst_idx;
	const struct exynos_drm_crtc_state *state;
	int i, ret;

	dp_log_kms(dev, "exynos_drm_dp_enable\n");

	if (subdev->state == DP_STATE_ON) {
		dp_log_info(dev, "DP(%d), state : %d\n", dp->id, subdev->state);
		return;
	}

	/*
	 * The compositor's modeset can land while the plug work is still link
	 * training: the core reports the connector connected on the type-C HPD,
	 * before we are. A stream started on an untrained link leaves the sink
	 * on a frozen partial frame. Wait for the work to finish (~33ms); poll
	 * rather than flush, since the work's detect() wants the connection
	 * mutex this commit holds. hpd_state turns HPD_PLUG before that call.
	 */
	for (i = 0; i < 100 && subdev->oob_plugged && !subdev->training_state &&
		    subdev->hpd_state != HPD_LT_FAILED; i++)
		usleep_range(5000, 6000);
	if (i)
		dp_log_info(dev, "waited %dms for link training\n", i * 5);

	/* An unplug must not park the link halfway through this. */
	mutex_lock(&subdev->pwlock);

	sst_idx = exynos_drm_dp_get_sst_idx(encoder);

	/*
	 * The link is parked, with its clocks off, or still being trained, or it
	 * came back too slow for the mode. Leave all of that to the plug work,
	 * which starts the stream once there is a link, or has userspace choose
	 * another mode. A training from here would make it miss an unplug.
	 */
	if (!subdev->training_state ||
	    (!subdev->vi[sst_idx - 1].dsc.enable &&
	     !exynos_drm_dp_mode_fits(subdev, &dp->cur_mode,
				      subdev->vi[sst_idx - 1].bpc))) {
		dp_log_info(dev, "no link to start this stream on yet\n");
		mutex_unlock(&subdev->pwlock);
		if (subdev->oob_plugged)
			mod_delayed_work(subdev->dp_wq, &subdev->hpd_plug_work, 0);
		return;
	}

	state = to_exynos_crtc_state(encoder->crtc->state);
	if (state->dp_dsc.slice_count &&
	    (state->dp_link_rate != READ_ONCE(subdev->good_rate) ||
	     state->dp_lane_count != READ_ONCE(subdev->good_lanes))) {
		ret = -ENOLINK;
		goto start_failed;
	}

	ret = exynos_drm_dp_stream_enable(subdev, sst_idx);
	if (ret)
		goto start_failed;

	WRITE_ONCE(subdev->stream_start_failures, 0);
	subdev->state = DP_STATE_ON;

	exynos_drm_dp_audio_stream_on(dp);

	mutex_unlock(&subdev->pwlock);

	/*
	 * The sink can have lost the link while the output was off, and what it
	 * says about that is not listened to then. So have a look, but not right
	 * now: it may still be waking up. If the link is known to be down, do
	 * not wait for the next try.
	 */
	if (subdev->failed_trainings)
		mod_delayed_work(subdev->dp_wq, &subdev->hpd_irq_work, 0);
	else
		queue_delayed_work(subdev->dp_wq, &subdev->hpd_irq_work, HZ);
	return;

start_failed:
	dp_log_err(dev, "stream start failed: %d\n", ret);
	if (subdev->stream_start_failures < DP_STREAM_START_RETRIES)
		subdev->stream_start_failures++;
	mutex_unlock(&subdev->pwlock);
	if (READ_ONCE(subdev->oob_plugged) &&
	    READ_ONCE(subdev->stream_start_failures) < DP_STREAM_START_RETRIES)
		mod_delayed_work(subdev->dp_wq, &subdev->hpd_plug_work,
				 msecs_to_jiffies(200));
}

static void exynos_drm_dp_disable(struct drm_encoder *encoder)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct exynos_dp_subdev *subdev = dp->subdev;
	struct device *dev = dp->dev;
	dp_sst_idx_t sst_idx;

	dp_log_kms(dev, "\n");

	mutex_lock(&subdev->pwlock);

	/*
	 * Only a live stream goes back to LINKED. After an unplug stop() has
	 * already parked the link and gated its clocks: OFF stays OFF, or the
	 * next plug skips start() and trains with AUX powered down.
	 */
	if (subdev->state != DP_STATE_ON) {
		dp_log_info(dev, "DP(%d), state : %d\n", dp->id, subdev->state);
		mutex_unlock(&subdev->pwlock);
		return;
	}

	exynos_drm_dp_audio_stream_off(dp);

	sst_idx = exynos_drm_dp_get_sst_idx(encoder);
	/* DSC */
	exynos_drm_dp_dsc_disable(encoder, sst_idx);
	exynos_drm_dp_stream_disable(subdev, sst_idx);

	subdev->state = DP_STATE_LINKED;
	mutex_unlock(&subdev->pwlock);
}

static bool exynos_drm_dp_mode_fits(struct exynos_dp_subdev *dp,
				   const struct drm_display_mode *mode,
				   unsigned int bpc)
{
	int lanes, rate, payload, overhead;

	if (!exynos_dp_uses_atomic_stream_config())
		return true;

	if (exynos_dp_mst_cap(dp))
		return true;

	/*
	 * HPD can become visible before link training has finished. After sleep
	 * the outputs come back before that too, but with what fit until then.
	 */
	lanes = READ_ONCE(dp->good_lanes);
	rate = drm_dp_bw_code_to_link_rate(READ_ONCE(dp->good_rate));
	if (!lanes || !rate)
		return true;

	payload = drm_dp_max_dprx_data_rate(rate, lanes);
	overhead = drm_dp_bw_overhead(lanes, mode->hdisplay, 0, bpc * 3 * 16, 0);

	return (u64)mode->clock * bpc * 3 * overhead <=
	       (u64)payload * 8 * 1000000;
}

void exynos_drm_dp_to_videoinfo(struct drm_encoder *encoder,
		const struct drm_display_mode *mode,
		struct exynos_dp_video_info *vi)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct device *dev = dp->dev;
	/*
	 * The connector is drm_bridge_connector_init()'s, held in dp->connector.
	 * The vendor's dp_encoder->dp_connector is never populated on this path
	 * and dereferencing it faults during the first modeset.
	 */
	struct drm_display_info *dp_info = &dp->connector->display_info;

	struct hdmi_avi_infoframe frame;
	u8 buf[HDMI_INFOFRAME_SIZE(AVI)];
	int ret;

	memset(vi, 0x0, sizeof(*vi));

	/*
	 * Pack the AVI InfoFrame here, where the mode and the connector are
	 * both in hand; stream enable only writes it out. A DP-to-HDMI bridge
	 * needs it to build its downstream output.
	 */
	ret = drm_hdmi_avi_infoframe_from_display_mode(&frame, dp->connector,
						       mode);
	if (ret < 0) {
		dp_log_err(dev, "failed to set up AVI infoframe: %d\n", ret);
	} else {
		/* Not every mode matches a CEA VIC, and then this comes back
		 * unset; the sink still wants a sane aspect ratio.
		 */
		if (frame.picture_aspect == HDMI_PICTURE_ASPECT_NONE) {
			if (mode->hdisplay == mode->vdisplay * 16 / 9)
				frame.picture_aspect = HDMI_PICTURE_ASPECT_16_9;
			else if (mode->hdisplay == mode->vdisplay * 4 / 3)
				frame.picture_aspect = HDMI_PICTURE_ASPECT_4_3;
		}

		if (of_machine_is_compatible("google,gs401") && dp->connector->state)
			drm_hdmi_avi_infoframe_colorimetry(&frame, dp->connector->state);
		ret = hdmi_avi_infoframe_pack(&frame, buf, sizeof(buf));
		if (ret < 0) {
			dp_log_err(dev, "failed to pack AVI infoframe: %d\n",
				   ret);
		} else {
			/* buf[3] is the checksum, which the hardware fills in */
			vi->avi_len = min_t(u8, buf[2], MAX_INFOFRAME_LENGTH);
			memcpy(vi->avi_data, &buf[4], vi->avi_len);
		}
	}

	drm_display_mode_to_videomode(mode, &vi->vm);
	vi->vrefresh = drm_mode_vrefresh(mode);

	/*
	 * The polarity of DP is set to the inverted value of DRM.
	 * DRM:	DRM_MODE_FLAG_PHSYNC -> DISPLAY_FLAGS_HSYNC_HIGH
	 *	DRM_MODE_FLAG_PVSYNC -> DISPLAY_FLAGS_VSYNC_HIGH
	 * DisplayPort: H/VSyncPolarity in HSP, VSP
	 *	0 = Active high pulse.
	 *	1 = Active low pulse.
	 */
	if (mode->flags & DRM_MODE_FLAG_PHSYNC)
		vi->hsync_pol = false;
	else
		vi->hsync_pol = true;
	if (mode->flags & DRM_MODE_FLAG_PVSYNC)
		vi->vsync_pol = false;
	else
		vi->vsync_pol = true;

	if (!dp_info->bpc && !exynos_dp_uses_atomic_stream_config())
		dp_info->bpc = DEFAULT_BPC;

	vi->bpc = exynos_dp_uses_atomic_stream_config() ?
		  EXYNOS_DP_OUTPUT_BPC : dp_info->bpc;

	dp_log_kms(dev, "%s, vrefresh(%d) pclock(%d khz) \
			hsync_pol(%d) vsync_pol(%d) bpc(%d)\n",
			mode->name, vi->vrefresh, mode->clock,
			vi->hsync_pol, vi->vsync_pol, vi->bpc);
}

static void exynos_drm_dp_mode_set(struct drm_encoder *encoder,
		const struct drm_display_mode *mode,
		const struct drm_display_mode *adjusted_mode)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct exynos_dp_subdev *subdev = dp->subdev;
	struct exynos_dp_video_info vi;
	struct device *dev = dp->dev;
	dp_sst_idx_t sst_idx;

	sst_idx = exynos_drm_dp_get_sst_idx(encoder);
	exynos_drm_dp_to_videoinfo(encoder, adjusted_mode, &vi);
	if (exynos_dp_uses_atomic_stream_config() && dp->connector && dp->connector->state)
		vi.bpc = dp->connector->state->max_bpc ?: EXYNOS_DP_OUTPUT_BPC;

	if (of_machine_is_compatible("google,gs401") && dp->connector &&
	    dp->connector->state) {
		if (dp->connector->state->hdr_output_metadata)
			exynos_dp_pack_hdr(&vi, dp->connector->state);
		vi.native_vsc = dp->connector->state->colorspace ==
			       DRM_MODE_COLORIMETRY_BT2020_RGB &&
			       !drm_dp_is_branch(subdev->dpcd);
	}

	if (exynos_dp_uses_atomic_stream_config() && encoder->crtc) {
		const struct drm_dsc_config *cfg =
			&to_exynos_crtc_state(encoder->crtc->state)->dp_dsc;

		if (cfg->slice_count) {
			vi.dsc.enable = true;
			vi.dsc.slice_count = cfg->slice_count;
			vi.dsc.chunk_size = cfg->slice_chunk_size;
			drm_dsc_pps_payload_pack(&vi.dsc.pps, cfg);
		}
	} else {
		vi.dsc.enable = exynos_drm_dp_dsc_enable(encoder, &vi, sst_idx);
	}
	exynos_drm_dp_videomode_set(subdev, &vi, sst_idx);

	drm_mode_copy(&dp->cur_mode, adjusted_mode);
	dp_log_info(dev, "SST%u %s = %s-%dHz (%u bpc, DSC %s)\n",	sst_idx,
			encoder->name, mode->name, drm_mode_vrefresh(mode),
			vi.bpc, vi.dsc.enable ? "on" : "off");
}


/*** connector functions ***/



static void exynos_drm_dp_destroy_encoder(struct drm_encoder *encoder)
{
	struct exynos_drm_dp *dp = encoder_to_dp(encoder);
	struct dp_encoder *dp_encoder = to_encoder(encoder);
	struct device *dev = dp->dev;

	dp_log_kms(dev, "encoder %d\n", encoder->base.id);
	drm_encoder_cleanup(encoder);

	kfree(dp_encoder);
}


static const struct drm_encoder_funcs exynos_drm_dp_encoder_funcs = {
	.destroy = exynos_drm_dp_destroy_encoder,
};

/* enable/disable/mode_set live on the bridge; the encoder is just the pipe. */
static const struct drm_encoder_helper_funcs
exynos_drm_dp_encoder_helper_funcs = {
};



static inline struct exynos_drm_dp *bridge_to_dp(struct drm_bridge *bridge)
{
	return container_of(bridge, struct exynos_drm_dp, bridge);
}

/*
 * The connector is built by drm_bridge_connector_init() on the DRM side, which
 * is also what routes the Type-C alt mode's HPD here: the DP alt mode driver
 * resolves the connector's "displayport" phandle and raises an out-of-band
 * hotplug event, which drm_bridge_connector turns into drm_bridge_hpd_notify().
 * A bridge that built its own connector would never see any of it.
 */
static int exynos_drm_dp_bridge_attach(struct drm_bridge *bridge,
				       struct drm_encoder *encoder,
				       enum drm_bridge_attach_flags flags)
{
	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	return 0;
}

static enum drm_connector_status
exynos_drm_dp_bridge_detect(struct drm_bridge *bridge,
			    struct drm_connector *connector)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);

	/*
	 * The notified state, not the register: there is no HPD wire on USB-C,
	 * SYSTEM_HPD_CONTROL only reads back what hpd_notify() forces into it,
	 * and drm_bridge_connector_detect() feeds this straight back into
	 * hpd_notify(). Reading the register closes that loop on itself.
	 */
	return dp->subdev->oob_plugged ?
		connector_status_connected : connector_status_disconnected;
}

static const struct drm_edid *
exynos_drm_dp_bridge_edid_read(struct drm_bridge *bridge,
			       struct drm_connector *connector)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);
	struct exynos_dp_subdev *subdev = dp->subdev;
	const struct drm_edid *drm_edid = NULL;
	u8 support_edid;

	/* After sleep there is no link yet, but it is still the same display. */
	if (exynos_dp_uses_atomic_stream_config() && !READ_ONCE(subdev->training_state))
		return READ_ONCE(subdev->good_lanes) ?
			drm_edid_dup(dp->last_edid) : NULL;

	if (drm_dp_dpcd_readb(&subdev->aux, DP_RECEIVE_PORT_0_CAP_0,
			     &support_edid) == 1 &&
	    support_edid & DP_LOCAL_EDID_PRESENT) {
		/* Runs once the caller has let go of the mode config mutex. */
		schedule_work(&dp->audio.plugged_work);

		drm_edid = drm_edid_read_ddc(connector, &subdev->aux.ddc);
	}

	/* The same goes for a link that was lost, and AUX with it. */
	if (!drm_edid && READ_ONCE(subdev->failed_trainings))
		return drm_edid_dup(dp->last_edid);

	drm_edid_free(dp->last_edid);
	dp->last_edid = drm_edid_dup(drm_edid);

	return drm_edid;
}

/* See exynos_drm_resume(). A mode that is no good is then left without stream. */
static bool exynos_drm_dp_restoring(struct exynos_drm_dp *dp)
{
	struct exynos_drm_private *private = dp->drm_dev->dev_private;

	return READ_ONCE(private->restoring);
}

static bool exynos_dp_hdmi_mode_fits(struct exynos_dp_subdev *dp,
				    const struct drm_display_info *info,
				    const struct drm_display_mode *mode,
				    unsigned int bpc)
{
	int limit = min_not_zero(info->max_tmds_clock,
				 READ_ONCE(dp->sst_max_tmds_clock));
	u64 clock;

	if (!drm_dp_is_branch(dp->dpcd) || !info->is_hdmi)
		return true;

	/* Compression on the DP link does not change downstream TMDS. */
	clock = drm_hdmi_compute_mode_clock(mode, bpc, DRM_OUTPUT_COLOR_FORMAT_RGB444);

	return clock && (!limit || clock <= (u64)limit * 1000);
}

static int exynos_dp_gs301_decon_id(struct drm_crtc *crtc)
{
	struct device_node *node = of_graph_get_port_parent(crtc->port);
	u32 id;
	int ret = -ENODEV;

	if (of_device_is_compatible(node, "google,gs301-decon") &&
	    !of_property_read_u32(node, "decon,id", &id))
		ret = id;
	of_node_put(node);

	return ret;
}

static u32 exynos_dp_decon_max_clk(struct drm_crtc *crtc)
{
	const struct decon_context *ctx = to_exynos_crtc(crtc)->ctx;

	return ctx->max_clk;
}

static bool exynos_dp_gs401_dsc_route(struct drm_crtc *crtc,
				    const struct drm_display_mode *mode)
{
	struct decon_context *ctx;

	if (!of_machine_is_compatible("google,gs401") ||
	    exynos_dp_gs301_decon_id(crtc) != 2)
		return false;

	ctx = to_exynos_crtc(crtc)->ctx;
	return ctx->max_clk && decon_dp_dsc_clk(mode, 2) <= ctx->max_clk;
}

static int exynos_dp_gs401_dsc_profile(struct exynos_dp_subdev *dp,
				     const struct drm_display_mode *mode,
				     unsigned int bpc, unsigned int max_clk,
				     u8 slices, u16 bpp, struct drm_dsc_config *cfg)
{
	const u8 *caps = dp->dsc_dpcd;
	u8 lanes = dp->lt_info.lane_cnt;
	u8 rate = dp->lt_info.link_rate;
	u8 line_buf_depth = drm_dp_dsc_sink_line_buf_depth(caps);
	u8 slice_cap = slices == 1 ? DP_DSC_1_PER_DP_DSC_SINK :
		       slices == 2 ? DP_DSC_2_PER_DP_DSC_SINK : DP_DSC_4_PER_DP_DSC_SINK;
	int max_throughput = drm_dp_dsc_branch_max_overall_throughput(dp->dsc_branch_dpcd,
								  true);
	int max_width = drm_dp_dsc_branch_max_line_width(dp->dsc_branch_dpcd);
	u16 slice_height;
	int overhead, payload, ret;

	/* Two encoders can each produce one or two equal-width RGB slices. */
	if (!READ_ONCE(dp->training_state) || dp->bist_use || exynos_dp_mst_cap(dp) ||
	    !drm_dp_sink_supports_fec(READ_ONCE(dp->fec_capable)) ||
	    !mode->hdisplay || mode->hdisplay % slices || !mode->vdisplay ||
	    decon_dp_dsc_clk(mode, min_t(u8, 2, slices)) > max_clk ||
	    (max_throughput && mode->clock > max_throughput) ||
	    max_width < 0 || (max_width && mode->hdisplay > max_width) ||
	    (mode->flags & (DRM_MODE_FLAG_INTERLACE | DRM_MODE_FLAG_DBLSCAN)) ||
	    (lanes != 1 && lanes != 2 && lanes != 4) ||
	    (rate != DP_LINK_BW_1_62 && rate != DP_LINK_BW_2_7 &&
	     rate != DP_LINK_BW_5_4 && rate != DP_LINK_BW_8_1))
		return -EINVAL;

	/* Prefer 24 lines and keep each slice a whole number of rows. */
	for (slice_height = 24; slice_height > 1; slice_height--)
		if (!(mode->vdisplay % slice_height))
			break;
	if (slice_height == 1)
		return -EINVAL;

	if (!drm_dp_sink_supports_dsc(caps) ||
	    (caps[DP_DSC_REV - DP_DSC_SUPPORT] & DP_DSC_MAJOR_MASK) != 1 ||
	    (caps[DP_DSC_REV - DP_DSC_SUPPORT] >> DP_DSC_MINOR_SHIFT) < 2 ||
	    !line_buf_depth ||
	    !(caps[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT] & DP_DSC_RGB) ||
	    !(caps[DP_DSC_DEC_COLOR_DEPTH_CAP - DP_DSC_SUPPORT] &
	      (bpc == 10 ? DP_DSC_10_BPC : DP_DSC_8_BPC)) ||
	    !(caps[DP_DSC_SLICE_CAP_1 - DP_DSC_SUPPORT] & slice_cap) ||
	    drm_dp_dsc_sink_max_slice_width(caps) < mode->hdisplay / slices ||
	    drm_dp_dsc_sink_max_slice_throughput(caps, mode->clock, true) <
			DIV_ROUND_UP(mode->clock, slices))
		return -EINVAL;

	overhead = drm_dp_bw_overhead(lanes, mode->hdisplay, slices, bpp,
				      DRM_DP_BW_OVERHEAD_DSC | DRM_DP_BW_OVERHEAD_FEC);
	payload = drm_dp_max_dprx_data_rate(drm_dp_bw_code_to_link_rate(rate), lanes);
	if ((u64)mode->clock * bpp * overhead > (u64)payload * 8 * 16 * 1000000)
		return -EINVAL;

	*cfg = (struct drm_dsc_config) {
		.dsc_version_major = 1,
		.dsc_version_minor = 2,
		.line_buf_depth = min_t(u8, 9, line_buf_depth),
		.convert_rgb = true,
		.block_pred_enable = caps[DP_DSC_BLK_PREDICTION_SUPPORT - DP_DSC_SUPPORT] &
				     DP_DSC_BLK_PREDICTION_IS_SUPPORTED,
		.pic_width = mode->hdisplay,
		.pic_height = mode->vdisplay,
		.bits_per_component = bpc,
		.bits_per_pixel = bpp,
		.slice_count = slices,
		.slice_width = mode->hdisplay / slices,
		.slice_height = slice_height,
	};

	drm_dsc_set_const_params(cfg);
	drm_dsc_set_rc_buf_thresh(cfg);
	ret = drm_dsc_setup_rc_params(cfg, DRM_DSC_1_2_444);
	if (ret)
		return ret;

	cfg->initial_scale_value = drm_dsc_initial_scale_value(cfg);
	return drm_dsc_compute_rc_parameters(cfg);
}

static int exynos_dp_gs401_dsc_config(struct exynos_dp_subdev *dp,
				     const struct drm_display_mode *mode,
				     unsigned int bpc, unsigned int max_clk,
				     struct drm_dsc_config *cfg)
{
	static const u8 slice_counts[] = { 2, 4, 1 };
	struct drm_dsc_config candidate;
	unsigned int i;
	int bpp;

	/* Keep the validated 8-bpp profile and allow 10-bpc input at 8-10 bpp. */
	for (bpp = bpc; bpp >= 8; bpp--) {
		for (i = 0; i < ARRAY_SIZE(slice_counts); i++) {
			if (!exynos_dp_gs401_dsc_profile(dp, mode, bpc, max_clk,
						       slice_counts[i], bpp << 4, &candidate)) {
				*cfg = candidate;
				return 0;
			}
		}
	}

	return -EINVAL;
}

static enum drm_mode_status
exynos_drm_dp_bridge_mode_valid(struct drm_bridge *bridge,
				const struct drm_display_info *info,
				const struct drm_display_mode *mode)
{
	struct exynos_dp_subdev *dp = bridge_to_dp(bridge)->subdev;

	if (exynos_drm_dp_restoring(bridge_to_dp(bridge)))
		return MODE_OK;

	guard(mutex)(&dp->lock);

	/* Wait for the post-training hotplug before exposing modes to fbdev. */
	if (exynos_dp_uses_atomic_stream_config() && !READ_ONCE(dp->training_state) &&
	    !READ_ONCE(dp->good_lanes))
		return MODE_BAD;

	if (exynos_dp_uses_atomic_stream_config()) {
		struct drm_encoder *encoder = bridge->encoder;
		struct drm_dsc_config cfg;
		struct drm_crtc *crtc;

		if (!exynos_dp_hdmi_mode_fits(dp, info, mode, EXYNOS_DP_OUTPUT_BPC))
			return MODE_CLOCK_HIGH;

		if (exynos_drm_dp_mode_fits(dp, mode, EXYNOS_DP_OUTPUT_BPC))
			return MODE_OK;

		drm_for_each_crtc(crtc, encoder->dev) {
			if (!(encoder->possible_crtcs & drm_crtc_mask(crtc)) ||
			    !exynos_dp_gs401_dsc_route(crtc, mode))
				continue;

			if (!exynos_dp_gs401_dsc_config(dp, mode, EXYNOS_DP_OUTPUT_BPC,
					exynos_dp_decon_max_clk(crtc), &cfg) ||
			    (info->bpc >= 10 &&
			     exynos_dp_hdmi_mode_fits(dp, info, mode, 10) &&
			     !exynos_dp_gs401_dsc_config(dp, mode, 10,
					exynos_dp_decon_max_clk(crtc), &cfg)))
				return MODE_OK;
		}

		return MODE_CLOCK_HIGH;
	}

	if (!exynos_drm_dp_mode_fits(dp, mode, EXYNOS_DP_OUTPUT_BPC))
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static void exynos_drm_dp_bridge_mode_set(struct drm_bridge *bridge,
					  const struct drm_display_mode *mode,
					  const struct drm_display_mode *adjusted_mode)
{
	exynos_drm_dp_mode_set(bridge->encoder, mode, adjusted_mode);
}

static bool exynos_dp_hdr_supported(struct exynos_dp_subdev *dp,
				    const struct drm_connector_state *state,
				    const struct drm_display_mode *mode)
{
	const struct drm_display_info *info = &state->connector->display_info;
	const struct drm_property_blob *blob = state->hdr_output_metadata;
	const struct hdr_output_metadata *metadata = blob->data;

	if (blob->length != sizeof(*metadata) ||
	    metadata->metadata_type != HDMI_STATIC_METADATA_TYPE1 ||
	    metadata->hdmi_metadata_type1.metadata_type != HDMI_STATIC_METADATA_TYPE1 ||
	    metadata->hdmi_metadata_type1.eotf != HDMI_EOTF_SMPTE_ST2084)
		return false;

	if (state->colorspace != DRM_MODE_COLORIMETRY_BT2020_RGB ||
	    state->max_requested_bpc < 10 ||
	    !(info->hdr_sink_metadata.hdmi_type1.eotf & BIT(HDMI_EOTF_SMPTE_ST2084)) ||
	    !READ_ONCE(dp->training_state) || exynos_dp_mst_cap(dp))
		return false;

	if (!drm_dp_is_branch(dp->dpcd))
		return info->bpc >= 10 && READ_ONCE(dp->vsc_colorimetry);

	return info->is_hdmi &&
	       (info->edid_hdmi_rgb444_dc_modes & DRM_EDID_HDMI_DC_30) &&
	       exynos_dp_hdmi_mode_fits(dp, info, mode, 10);
}

static int
exynos_drm_dp_bridge_atomic_check(struct drm_bridge *bridge,
				  struct drm_bridge_state *bridge_state,
				  struct drm_crtc_state *crtc_state,
				  struct drm_connector_state *conn_state)
{
	struct exynos_dp_subdev *dp = bridge_to_dp(bridge)->subdev;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	const struct drm_display_info *info = &conn_state->connector->display_info;
	struct exynos_drm_crtc_state *state = to_exynos_crtc_state(crtc_state);
	struct drm_dsc_config *cfg = &state->dp_dsc;
	const struct drm_crtc_state *old_crtc_state;
	const struct drm_dsc_config *old_cfg;
	struct drm_connector_state *old_state;
	struct drm_dsc_config checked = {};
	bool gs401 = of_machine_is_compatible("google,gs401");
	bool hdr = gs401 && conn_state->hdr_output_metadata;
	bool allow_10bpc, dsc_route;
	unsigned int bpc = EXYNOS_DP_OUTPUT_BPC;

	if (!exynos_dp_uses_atomic_stream_config())
		return 0;

	old_state = drm_atomic_get_old_connector_state(conn_state->state,
						       conn_state->connector);
	if (gs401 && old_state &&
	    (!drm_connector_atomic_hdr_metadata_equal(old_state, conn_state) ||
	     old_state->colorspace != conn_state->colorspace))
		crtc_state->mode_changed = true;

	if (exynos_drm_dp_restoring(bridge_to_dp(bridge)) ||
	    (!crtc_state->mode_changed && !crtc_state->connectors_changed)) {
		old_state = drm_atomic_get_old_connector_state(conn_state->state,
							       conn_state->connector);
		if (old_state)
			conn_state->max_bpc = old_state->max_bpc;
		return 0;
	}

	guard(mutex)(&dp->lock);

	if (!exynos_dp_hdmi_mode_fits(dp, info, mode, bpc))
		return -EINVAL;

	if (hdr) {
		if (crtc_state->degamma_lut || !exynos_dp_hdr_supported(dp, conn_state, mode))
			return -EINVAL;
	} else if (gs401 && conn_state->colorspace != DRM_MODE_COLORIMETRY_DEFAULT &&
		   (conn_state->colorspace != DRM_MODE_COLORIMETRY_BT2020_RGB ||
		    (!drm_dp_is_branch(dp->dpcd) && !READ_ONCE(dp->vsc_colorimetry)) ||
		    (drm_dp_is_branch(dp->dpcd) && !info->is_hdmi))) {
		return -EINVAL;
	}

	dsc_route = exynos_dp_gs401_dsc_route(crtc_state->crtc, mode);
	allow_10bpc = hdr || (!crtc_state->degamma_lut && (conn_state->max_requested_bpc >= 10 &&
			     info->bpc >= 10 && READ_ONCE(dp->training_state) &&
			     !exynos_dp_mst_cap(dp) &&
			     exynos_dp_hdmi_mode_fits(dp, info, mode, 10)));

	if (allow_10bpc && exynos_drm_dp_mode_fits(dp, mode, 10)) {
		bpc = 10;
	} else if (allow_10bpc && dsc_route &&
		   !exynos_dp_gs401_dsc_config(dp, mode, 10,
					    exynos_dp_decon_max_clk(crtc_state->crtc), &checked)) {
		bpc = 10;
	} else {
		if (hdr)
			return -EINVAL;

		memset(&checked, 0, sizeof(checked));
		if (!exynos_drm_dp_mode_fits(dp, mode, bpc) &&
		    (!dsc_route || exynos_dp_gs401_dsc_config(dp, mode, bpc,
				exynos_dp_decon_max_clk(crtc_state->crtc), &checked)))
			return -EINVAL;
	}

	conn_state->max_bpc = bpc;
	*cfg = checked;
	state->dp_link_rate = cfg->slice_count ? dp->lt_info.link_rate : 0;
	state->dp_lane_count = cfg->slice_count ? dp->lt_info.lane_cnt : 0;
	old_crtc_state = drm_atomic_get_old_crtc_state(conn_state->state, crtc_state->crtc);
	old_cfg = &to_exynos_crtc_state(old_crtc_state)->dp_dsc;
	if (old_cfg->slice_count != cfg->slice_count ||
	    old_cfg->bits_per_pixel != cfg->bits_per_pixel ||
	    old_cfg->line_buf_depth != cfg->line_buf_depth ||
	    old_cfg->block_pred_enable != cfg->block_pred_enable)
		crtc_state->mode_changed = true;

	old_state = drm_atomic_get_old_connector_state(conn_state->state,
						       conn_state->connector);

	if (old_state && old_state->crtc == crtc_state->crtc &&
	    old_state->max_bpc != bpc)
		crtc_state->mode_changed = true;

	return 0;
}

static void exynos_drm_dp_bridge_atomic_enable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	exynos_drm_dp_enable(bridge->encoder);
}

static void exynos_drm_dp_bridge_atomic_disable(struct drm_bridge *bridge,
						struct drm_atomic_commit *state)
{
	exynos_drm_dp_disable(bridge->encoder);
}

/*
 * Called by drm_bridge_connector when typec_displayport reports the sink's
 * HPD through drm_connector_oob_hotplug_event().
 */
static void exynos_drm_dp_bridge_hpd_notify(struct drm_bridge *bridge,
					    struct drm_connector *connector,
					    enum drm_connector_status status)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);
	struct exynos_dp_subdev *subdev = dp->subdev;
	bool plugged = status == connector_status_connected;

	dp_log_info(dp->dev, "HPD notify: %s\n", plugged ? "plug" : "unplug");

	if (subdev->oob_plugged == plugged) {
		if (!plugged)
			return;

		/* Queueing does nothing if a next try waits already. */
		if (READ_ONCE(subdev->hpd_state) == HPD_LT_FAILED)
			queue_delayed_work(subdev->dp_wq, &subdev->hpd_plug_work, 0);
		else if (READ_ONCE(subdev->state) != DP_STATE_ON)
			return;
		/* Only the waits after a training are not to be cut short. */
		else if (READ_ONCE(subdev->failed_trainings) > DP_RETRAIN_LONG_WAIT ||
			 (!READ_ONCE(subdev->failed_trainings) &&
			  !READ_ONCE(subdev->lost_trainings)))
			mod_delayed_work(subdev->dp_wq, &subdev->hpd_irq_work, 0);
		else
			queue_delayed_work(subdev->dp_wq, &subdev->hpd_irq_work, 0);
		return;
	}

	subdev->oob_plugged = plugged;
	/* exynos_drm_dp_resume() goes on from there. */
	if (READ_ONCE(subdev->suspended))
		return;

	dp_reg_set_hpd_force(subdev->id, plugged);
	dp_log_info(dp->dev, "HPD force now %#x\n",
		    dp_link_read(subdev->id, SYSTEM_HPD_CONTROL));

	/* The last one has to run last, even if it is waiting already. */
	if (plugged)
		mod_delayed_work(subdev->dp_wq, &subdev->hpd_plug_work, 0);
	else
		mod_delayed_work(subdev->dp_wq, &subdev->hpd_unplug_work, 0);
}

/*
 * DisplayPort audio. The DP block's audio engine is fed by PDMA0 through
 * exynos-dp-dma.c; this side is the vendor's dp_hw_*_audio() sequence in
 * asynchronous clock mode. Maud for Naud = 32768, indexed by link rate
 * (RBR, HBR, HBR2, HBR3) and sample rate.
 */
static const u32 dp_audio_fs_hz[] = {
	32000, 44100, 48000, 88200, 96000, 176400, 192000
};

static const u32 dp_audio_maud[4][7] = {
	{ 3314, 4567, 4971, 9134, 9942, 18269, 19884 },
	{ 1988, 2740, 2983, 5481, 5965, 10961, 11930 },
	{ 994, 1370, 1491, 2740, 2983, 5481, 5965 },
	{ 663, 913, 994, 1827, 1988, 3654, 3977 },
};

static int dp_audio_rate_index(u32 ls_clk)
{
	switch (ls_clk) {
	case 810000000: return 3;
	case 540000000: return 2;
	case 270000000: return 1;
	default: return 0;
	}
}

/*
 * Width of the container a sample arrives in, which is not the width of the
 * sample: a 24-bit sample is three bytes in S24_3LE and four in S24_LE, and
 * the block has to be told which, because the burst size and the container
 * select below are counted in the container.
 *
 * snd_pcm_format_physical_width() answers this, but it lives in the PCM core,
 * which is a module in most configurations while this driver is not; calling
 * it leaves vmlinux with an undefined symbol. Only the widths the switch in
 * exynos_drm_dp_audio_prepare() accepts can reach here, so the handful of
 * formats that carry them is short enough to say out loud. The values are
 * the ones in sound/core/pcm_misc.c.
 */
static int dp_audio_container_width(snd_pcm_format_t fmt)
{
	switch (fmt) {
	case SNDRV_PCM_FORMAT_S16_LE:
	case SNDRV_PCM_FORMAT_S16_BE:
	case SNDRV_PCM_FORMAT_U16_LE:
	case SNDRV_PCM_FORMAT_U16_BE:
		return 16;
	case SNDRV_PCM_FORMAT_S20_3LE:
	case SNDRV_PCM_FORMAT_S20_3BE:
	case SNDRV_PCM_FORMAT_U20_3LE:
	case SNDRV_PCM_FORMAT_U20_3BE:
	case SNDRV_PCM_FORMAT_S24_3LE:
	case SNDRV_PCM_FORMAT_S24_3BE:
	case SNDRV_PCM_FORMAT_U24_3LE:
	case SNDRV_PCM_FORMAT_U24_3BE:
		return 24;
	case SNDRV_PCM_FORMAT_S20_LE:
	case SNDRV_PCM_FORMAT_S20_BE:
	case SNDRV_PCM_FORMAT_U20_LE:
	case SNDRV_PCM_FORMAT_U20_BE:
	case SNDRV_PCM_FORMAT_S24_LE:
	case SNDRV_PCM_FORMAT_S24_BE:
	case SNDRV_PCM_FORMAT_U24_LE:
	case SNDRV_PCM_FORMAT_U24_BE:
		return 32;
	default:
		return -EINVAL;
	}
}

static int dp_audio_rate_code(unsigned int rate)
{
	int fs;

	for (fs = 0; fs < ARRAY_SIZE(dp_audio_fs_hz); fs++)
		if (dp_audio_fs_hz[fs] == rate)
			return fs;

	return -EINVAL;
}

/* Called with audio.lock held and a stream running. */
static void exynos_drm_dp_audio_configure(struct exynos_drm_dp *dp)
{
	const struct hdmi_codec_params *hparms = &dp->audio.params;
	int phys = dp->audio.container_width;
	u32 fs = dp_audio_rate_code(hparms->sample_rate);
	u32 ls_clk, burst, pcm_size, word_len, word_max, ch = hparms->channels;
	u8 frame[HDMI_INFOFRAME_SIZE(AUDIO)];
	u32 id = dp->subdev->id;

	switch (hparms->sample_width) {
	case 16:
		pcm_size = 0; word_len = 1; word_max = 0;
		break;
	case 20:
		pcm_size = 1; word_len = 5; word_max = 0;
		break;
	default:
		pcm_size = 2; word_len = 5; word_max = 1;
		break;
	}

	/* words per frame, the DMA's burst; same formula as exynos-dp-dma.c */
	burst = phys * ch / 32;

	ls_clk = dp_reg_get_ls_clk(id);

	dp_link_write_mask(id, SYSTEM_SST1_FUNCTION_ENABLE, ~0, SST1_AUDIO_FUNC_EN);
	dp_link_write_mask(id, SYSTEM_SST1_FUNCTION_ENABLE, ~0, SST1_AUDIO_FIFO_FUNC_EN);

	dp_link_write_mask(id, SST1_MAIN_CONTROL, 0, MAUD_MODE);
	dp_link_write(id, SST1_MAUD_MASTER_MODE, hparms->sample_rate);
	dp_link_write(id, SST1_NAUD_MASTER_MODE, ls_clk / 2);
	dp_link_write_mask(id, SST1_MAUD_SFR_CONFIGURE,
			   dp_audio_maud[dp_audio_rate_index(ls_clk)][fs],
			   MAUD_SFR_CONFIG);
	dp_link_write_mask(id, SST1_NAUD_SFR_CONFIGURE, 32768, NAUD_SFR_CONFIG);

	dp_link_write_mask(id, SST1_AUDIO_CONTROL, (burst - 1) << 18, DMA_BURST_SEL);
	dp_link_write_mask(id, SST1_AUDIO_CONTROL, pcm_size << 13, PCM_SIZE);
	/* 16-bit samples ride two per word (PACKED_MODE2); 32-bit containers as is */
	dp_link_write_mask(id, SST1_AUDIO_CONTROL, (phys == 32 ? 0 : 2) << 16,
			   AUDIO_BIT_MAPPING_TYPE);
	dp_link_write_mask(id, SST1_AUDIO_BUFFER_CONTROL, (ch - 1) << 12,
			   MASTER_AUDIO_CHANNEL_COUNT);
	dp_link_write_mask(id, SST1_AUDIO_CHANNEL_1_2_STATUS_CTRL_0,
			   3 << 28 |
			   (hparms->iec.status[3] & IEC958_AES3_CON_FS) << 24 |
			   ch << 20 | ch << 16,
			   CLK_ACCUR | FS_FREQ | CH_NUM | SOURCE_NUM);
	dp_link_write_mask(id, SST1_AUDIO_CHANNEL_1_2_STATUS_CTRL_1,
			   word_len << 1 | word_max, WORD_LENGTH | WORD_MAX);
	dp_link_write_mask(id, SST1_AUDIO_CONTROL, ~0, AUDIO_CH_STATUS_SAME);

	/* the SDP header is the hardware's: skip the HDMI header and checksum */
	hdmi_audio_infoframe_pack_only(&hparms->cea, frame, sizeof(frame));
	dp_reg_set_infoframe_data(id, SST1_INFOFRAME_AUDIO_PACKET_DATA_SET0,
				  frame + HDMI_INFOFRAME_HEADER_SIZE,
				  HDMI_AUDIO_INFOFRAME_SIZE);
	dp_link_write_mask(id, SST1_INFOFRAME_UPDATE_CONTROL, ~0, AUDIO_INFO_UPDATE);
	dp_link_write_mask(id, SST1_INFOFRAME_SEND_CONTROL, ~0, AUDIO_INFO_SEND);

	dp_log_info(dp->dev, "audio: %u Hz, %u ch, %d-bit in %d, burst %u, ls %u\n",
		    hparms->sample_rate, ch, hparms->sample_width, phys, burst,
		    ls_clk);
}

/* The DMA requests are up to the sound driver, which knows when the DMA runs. */
static void exynos_drm_dp_audio_start(struct exynos_drm_dp *dp)
{
	u32 id = dp->subdev->id;

	dp_link_write_mask(id, SST1_AUDIO_ENABLE, ~0, AUDIO_EN);
	dp_link_write_mask(id, SST1_AUDIO_MASTER_TIMING_GEN, ~0,
			   AUDIO_MASTER_TIME_GEN);
}

static void exynos_drm_dp_audio_stop(struct exynos_drm_dp *dp)
{
	u32 id = dp->subdev->id;

	dp_link_write_mask(id, SST1_AUDIO_CONTROL, 0, DMA_REQ_GEN_EN);
	if (dp_link_read(id, SST1_AUDIO_ENABLE) & AUDIO_EN) {
		usleep_range(1000, 2000);
		dp_link_write_mask(id, SST1_AUDIO_MASTER_TIMING_GEN, 0,
				   AUDIO_MASTER_TIME_GEN);
		dp_link_write_mask(id, SST1_AUDIO_ENABLE, 0, AUDIO_EN);
		dp_link_write_mask(id, SST1_MAIN_FIFO_CONTROL, ~0, CLEAR_AUDIO_FIFO);
	}
}

/*
 * The display can play sound once it is known to have speakers and a stream is
 * running, in either order. get_modes() fills in display_info under the mode
 * config mutex.
 */
static void exynos_drm_dp_audio_plugged_work(struct work_struct *work)
{
	struct exynos_drm_dp *dp = container_of(work, struct exynos_drm_dp,
						audio.plugged_work);
	bool plugged;

	mutex_lock(&dp->drm_dev->mode_config.mutex);
	plugged = dp->connector->display_info.has_audio;
	mutex_unlock(&dp->drm_dev->mode_config.mutex);

	mutex_lock(&dp->audio.lock);
	plugged &= dp->audio.stream_on;
	mutex_unlock(&dp->audio.lock);

	drm_connector_hdmi_audio_plugged_notify(dp->connector, plugged);
}

/* The registers are only to be touched between these two. */
static void exynos_drm_dp_audio_stream_on(struct exynos_drm_dp *dp)
{
	mutex_lock(&dp->audio.lock);
	dp->audio.stream_on = true;
	if (dp->audio.prepared)
		exynos_drm_dp_audio_configure(dp);
	if (dp->audio.unmuted) {
		exynos_drm_dp_audio_start(dp);
		/* except here, where the DMA is waiting for a stream */
		dp_link_write_mask(dp->subdev->id, SST1_AUDIO_CONTROL, ~0,
				   DMA_REQ_GEN_EN);
	}
	mutex_unlock(&dp->audio.lock);
	schedule_work(&dp->audio.plugged_work);
}

static void exynos_drm_dp_audio_stream_off(struct exynos_drm_dp *dp)
{
	mutex_lock(&dp->audio.lock);
	if (dp->audio.stream_on)
		exynos_drm_dp_audio_stop(dp);
	dp->audio.stream_on = false;
	mutex_unlock(&dp->audio.lock);
	schedule_work(&dp->audio.plugged_work);
}

static int exynos_drm_dp_audio_prepare(struct drm_bridge *bridge,
				       struct drm_connector *connector,
				       struct hdmi_codec_daifmt *fmt,
				       struct hdmi_codec_params *hparms)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);
	int phys = dp_audio_container_width(fmt->bit_fmt);
	int burst = phys * hparms->channels / 32;

	if (phys < 0 || burst < 1 || burst > 8 ||
	    dp_audio_rate_code(hparms->sample_rate) < 0)
		return -EINVAL;
	if (hparms->sample_width != 16 && hparms->sample_width != 20 &&
	    hparms->sample_width != 24)
		return -EINVAL;
	/* It would go out marked as PCM, and be played as noise. */
	if (hparms->iec.status[0] & IEC958_AES0_NONAUDIO)
		return -EINVAL;

	mutex_lock(&dp->audio.lock);
	dp->audio.params = *hparms;
	dp->audio.container_width = phys;
	dp->audio.prepared = true;
	if (dp->audio.stream_on)
		exynos_drm_dp_audio_configure(dp);
	mutex_unlock(&dp->audio.lock);

	return 0;
}

static int exynos_drm_dp_audio_mute_stream(struct drm_bridge *bridge,
					   struct drm_connector *connector,
					   bool mute, int direction)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);

	mutex_lock(&dp->audio.lock);
	dp->audio.unmuted = !mute;
	if (dp->audio.stream_on) {
		if (mute)
			exynos_drm_dp_audio_stop(dp);
		else
			exynos_drm_dp_audio_start(dp);
	}
	mutex_unlock(&dp->audio.lock);

	return 0;
}

static void exynos_drm_dp_audio_shutdown(struct drm_bridge *bridge,
					 struct drm_connector *connector)
{
	struct exynos_drm_dp *dp = bridge_to_dp(bridge);
	u32 id = dp->subdev->id;

	mutex_lock(&dp->audio.lock);
	dp->audio.prepared = false;
	dp->audio.unmuted = false;
	if (dp->audio.stream_on) {
		exynos_drm_dp_audio_stop(dp);
		dp_link_write_mask(id, SYSTEM_SST1_FUNCTION_ENABLE, 0, SST1_AUDIO_FIFO_FUNC_EN);
		dp_link_write_mask(id, SYSTEM_SST1_FUNCTION_ENABLE, 0, SST1_AUDIO_FUNC_EN);
	}
	mutex_unlock(&dp->audio.lock);
}

static const struct drm_bridge_funcs exynos_drm_dp_bridge_funcs = {
	.dp_audio_prepare = exynos_drm_dp_audio_prepare,
	.dp_audio_mute_stream = exynos_drm_dp_audio_mute_stream,
	.dp_audio_shutdown = exynos_drm_dp_audio_shutdown,
	.hpd_notify = exynos_drm_dp_bridge_hpd_notify,
	.attach = exynos_drm_dp_bridge_attach,
	.detect = exynos_drm_dp_bridge_detect,
	.edid_read = exynos_drm_dp_bridge_edid_read,
	.mode_valid = exynos_drm_dp_bridge_mode_valid,
	.mode_set = exynos_drm_dp_bridge_mode_set,
	.atomic_check = exynos_drm_dp_bridge_atomic_check,
	.atomic_enable = exynos_drm_dp_bridge_atomic_enable,
	.atomic_disable = exynos_drm_dp_bridge_atomic_disable,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_get_input_bus_fmts = drm_atomic_helper_bridge_propagate_bus_fmt,
};

static struct dp_encoder *dp_encoder_alloc(struct exynos_drm_dp *dp)
{
	struct dp_encoder *dp_encoder;

	dp_encoder = kzalloc(sizeof(*dp_encoder), GFP_KERNEL);
	if (!dp_encoder)
		return NULL;

	dp_encoder->dp = dp;
	dp_encoder->output_type = dp->output_type;
	dp_encoder->sst_idx = DP_SST_UNKNOWN;

	return dp_encoder;
}


static int exynos_drm_dp_init_encoder(struct dp_encoder *dp_encoder)
{
	struct exynos_drm_dp *dp = dp_encoder->dp;
	struct drm_device *drm_dev = dp->drm_dev;
	struct drm_encoder *encoder = &dp_encoder->base;
	dp_sst_idx_t sst_id;

	drm_encoder_init(drm_dev, encoder, &exynos_drm_dp_encoder_funcs,
			 DRM_MODE_ENCODER_TMDS, "exynos_dp%u", dp->id);

	drm_encoder_helper_add(encoder, &exynos_drm_dp_encoder_helper_funcs);

	for (sst_id = DP_SST_1; sst_id <= DP_SST_MAX; sst_id++)
		encoder->possible_crtcs |= exynos_drm_dp_find_possible_crtc(dp, sst_id);

	dp_log_info(dp->dev, "Success to create %s(possible_crtcs:%#x)\n",
		    encoder->name, encoder->possible_crtcs);

	return 0;
}

static ssize_t exynos_drm_dp_aux_transfer(struct drm_dp_aux *aux,
		struct drm_dp_aux_msg *msg)
{
	struct exynos_dp_subdev *subdev = to_subdev(aux);
	struct device *dev = subdev->dev;
	u8 *buffer = msg->buffer;
	int transferred = 0;
	u32 id = subdev->id;

	dp_log_enter(dev);

	if (subdev->state == DP_STATE_OFF)
		return -ETIMEDOUT;

	if (subdev->hpd_state == HPD_UNPLUG)
		return -ETIMEDOUT;

	if (!dp_reg_get_hpd_status(subdev->id))
		return -ETIMEDOUT;

	switch (msg->request & ~DP_AUX_I2C_MOT) {
	case DP_AUX_NATIVE_WRITE:
		transferred = dp_reg_dpcd_write_burst(id, msg->address,
				msg->size, buffer);
		break;
	case DP_AUX_NATIVE_READ:
		transferred = dp_reg_dpcd_read_burst(id, msg->address,
				msg->size, buffer);
		break;
	/*
	 * The request nibble is the AUX command the hardware takes, MOT bit
	 * included. DRM clears MOT on the last message of an I2C transfer;
	 * forcing it on left every EDID read unterminated.
	 */
	case DP_AUX_I2C_WRITE:
	case DP_AUX_I2C_WRITE_STATUS_UPDATE:
		/*
		 * The STOP after an I2C write (i2c-dev write(2), as dms's EDID
		 * offset write) is an address-only *write* with MOT clear. The
		 * XREAL never answers that shape and the engine then stays BUSY
		 * for good; the STOP after a read is answered. The vendor never
		 * sends any address-only request. Send every STOP as a read.
		 */
		if (!msg->size && !(msg->request & DP_AUX_I2C_MOT))
			return dp_reg_aux_read(id, DP_AUX_I2C_READ, msg->address,
					0, buffer);
		return dp_reg_aux_write(id, msg->request & 0xf, msg->address,
				msg->size, buffer);
	case DP_AUX_I2C_READ:
		return dp_reg_aux_read(id, msg->request & 0xf, msg->address,
				msg->size, buffer);
	default:
		dp_log_err(dev, "invalid msg request(%#x)\n", msg->request);
		return -EINVAL;
	}

	return transferred > 0 ? transferred : -EBUSY;
}

static void exynos_drm_dp_subdev_detect(struct device *dev)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);
	struct drm_device *drm_dev = dp->drm_dev;

	dp_log_kms(dev, "\n");
	/*
	 * Unconditional: the Type-C attach already announced "connected"
	 * before training ran, so the status has not changed and
	 * drm_helper_hpd_irq_event() would stay silent. Userspace probed on
	 * that first event with AUX still down, got no EDID, and locked in
	 * 640x480; this second event makes it probe again now that it can.
	 */
	drm_kms_helper_hotplug_event(drm_dev);
}

static int exynos_drm_dp_subdev_bind(struct device *dev,
		struct exynos_drm_dp *dp)
{
	struct exynos_dp_subdev *subdev = NULL;
	struct drm_device *drm_dev = dp->drm_dev;
	int ret = 0;

	ret = exynos_drm_dp_subdev_probe(dp->id, dev, drm_dev, &subdev);
	if (ret < 0)
		return ret;

	dp->subdev = subdev;
	subdev->aux.name = kasprintf(GFP_KERNEL, "%s%d-aux", DEV_NAME, dp->id);
	subdev->aux.transfer = exynos_drm_dp_aux_transfer;
	subdev->aux.dev = dev;
	subdev->aux.drm_dev = drm_dev;
	subdev->detect = exynos_drm_dp_subdev_detect;
	subdev->state = DP_STATE_OFF;

	ret = drm_dp_aux_register(&subdev->aux);
	if (ret) {
		dp_log_err(dev, "failed to aux_register, %d\n", ret);
		goto err_aux_register;
	}

	if (dp_reg_get_hpd_status(subdev->id))
		exynos_drm_dp_reset(subdev);

	dp_log_dbg(dev, "%s registered for aux_transfer\n", subdev->aux.name);

	return 0;

err_aux_register:
	kfree(subdev->aux.name);
	destroy_workqueue(subdev->dp_wq);
	return ret;
}

static int exynos_drm_dp_bind(struct device *dev,
		struct device *master, void *data)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);
	struct dp_encoder *dp_encoder;
	struct drm_connector *connector;
	struct drm_device *drm_dev = data;
	int ret = 0;

	dp_log_enter(dev);
	dp->drm_dev = drm_dev;

	dp_encoder = dp_encoder_alloc(dp);
	if (IS_ERR_OR_NULL(dp_encoder))
		goto err_encoder_init;
	ret = exynos_drm_dp_init_encoder(dp_encoder);
	if (ret < 0)
		goto err_encoder_init;

	dp->encoder = &dp_encoder->base;

	/*
	 * The bridge owns the connector, so the mode and EDID come from its
	 * callbacks rather than this driver's own drm_connector, and HPD from
	 * the alt mode reaches it through drm_bridge_connector.
	 */
	ret = drm_bridge_attach(dp->encoder, &dp->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret < 0)
		goto err_encoder_init;

	connector = drm_bridge_connector_init(drm_dev, dp->encoder);
	if (IS_ERR(connector)) {
		ret = PTR_ERR(connector);
		goto err_encoder_init;
	}

	if (of_machine_is_compatible("google,gs401")) {
		ret = drm_mode_create_dp_colorspace_property(connector,
					BIT(DRM_MODE_COLORIMETRY_BT2020_RGB));
		if (ret)
			goto err_encoder_init;
		drm_connector_attach_colorspace_property(connector);
		drm_connector_attach_hdr_output_metadata_property(connector);
	}

	ret = drm_connector_attach_encoder(connector, dp->encoder);
	if (ret < 0)
		goto err_encoder_init;

	dp->connector = connector;

	/*
	 * DPOSC has to run before the first link register access, and pd_hsi0
	 * has to be up before DPOSC: the CMU stalls on the DP_LINK Q-channel
	 * otherwise, which the SoC answers with a reset. Component bind is
	 * past both.
	 */
	ret = clk_prepare_enable(dp->dposc);
	if (ret < 0) {
		dp_log_err(dp->dev, "cannot enable dposc, %d\n", ret);
		goto err_encoder_init;
	}
	ret = clk_prepare_enable(dp->pclk);
	if (ret < 0) {
		dp_log_err(dp->dev, "cannot enable pclk, %d\n", ret);
		clk_disable_unprepare(dp->dposc);
		goto err_encoder_init;
	}

	usleep_range(10000, 10030);

	ret = exynos_drm_dp_subdev_bind(dev, dp);
	if (ret < 0)
		goto err_clk;

	if (clk_get_rate(dp->dposc) != 40000000)
		dp_log_err(dp->dev, "dposc is %lu Hz, not 40 MHz\n",
			   clk_get_rate(dp->dposc));
	/* the OSC dividers are in MHz, so they follow whatever DPOSC runs at */
	dp->subdev->osc_mhz = DIV_ROUND_CLOSEST(clk_get_rate(dp->dposc),
						1000000);

	ret = exynos_drm_dp_start(dp->subdev);
	if (ret < 0)
		dp_log_err(dp->dev, "cannot start DP[%d], %d\n", dp->id, ret);

	dp->is_mst = false;

	device_create_file(dev, &dev_attr_dump_sfr);
	device_create_file(dev, &dev_attr_link_lane);
	device_create_file(dev, &dev_attr_bist_mode);
	device_create_file(dev, &dev_attr_debug_hpd_irq);
	device_create_file(dev, &dev_attr_debug_lt);

	dp_log_exit(dev);

	return 0;

err_clk:
	clk_disable_unprepare(dp->pclk);
	clk_disable_unprepare(dp->dposc);
err_encoder_init:
	/* It is freed along with this bind. */
	dp->subdev = NULL;
	if (dp_encoder)
		exynos_drm_dp_destroy_encoder(&dp_encoder->base);
	dp_log_err(dev, "failed: drm_encoder/bridge attach: %d\n", ret);
	return ret;
}

static void exynos_drm_dp_unbind(struct device *dev, struct device *master,
			     void *data)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *subdev = dp->subdev;

	dp_log_enter(dev);

	/* They use what is freed below. */
	device_remove_file(dev, &dev_attr_dump_sfr);
	device_remove_file(dev, &dev_attr_link_lane);
	device_remove_file(dev, &dev_attr_bist_mode);
	device_remove_file(dev, &dev_attr_debug_hpd_irq);
	device_remove_file(dev, &dev_attr_debug_lt);

	cancel_delayed_work_sync(&subdev->hpd_plug_work);
	cancel_delayed_work_sync(&subdev->hpd_unplug_work);
	cancel_delayed_work_sync(&subdev->hpd_irq_work);
	cancel_delayed_work_sync(&subdev->fec_check_work);

	exynos_drm_dp_stop(subdev);
	disable_irq(subdev->irq);

	/* The interrupt can have queued them again until now. */
	cancel_delayed_work_sync(&subdev->hpd_plug_work);
	cancel_delayed_work_sync(&subdev->hpd_unplug_work);
	cancel_delayed_work_sync(&subdev->hpd_irq_work);
	cancel_delayed_work_sync(&subdev->fec_check_work);

	drm_dp_aux_unregister(&subdev->aux);
	cancel_work_sync(&dp->audio.plugged_work);

	destroy_workqueue(subdev->dp_wq);
	mutex_destroy(&subdev->lock);
	mutex_destroy(&subdev->pwlock);
	kfree(subdev->aux.name);
	drm_edid_free(dp->last_edid);
	dp->last_edid = NULL;

	clk_disable_unprepare(dp->pclk);
	clk_disable_unprepare(dp->dposc);

	/* It is freed along with this bind. */
	dp->subdev = NULL;

	dp_log_exit(dev);
	return;
}

static const struct component_ops exynos_drm_dp_ops = {
	.bind	= exynos_drm_dp_bind,
	.unbind	= exynos_drm_dp_unbind,
};

static int exynos_drm_dp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_drm_dp *dp;

	int ret = 0;

	dp = devm_drm_bridge_alloc(dev, struct exynos_drm_dp, bridge,
				   &exynos_drm_dp_bridge_funcs);
	if (IS_ERR(dp))
		return PTR_ERR(dp);

	dp->dev = dev;
	dp->bridge.of_node = dev->of_node;
	dp->bridge.type = DRM_MODE_CONNECTOR_DisplayPort;
	dp->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			 DRM_BRIDGE_OP_HPD | DRM_BRIDGE_OP_DP_AUDIO;
	dp->bridge.hdmi_audio_dev = dev;
	dp->bridge.hdmi_audio_max_i2s_playback_channels = 8;
	dp->bridge.hdmi_audio_dai_port = -1;
	drm_bridge_add(&dp->bridge);

	dp->id = 0;
	// TODO: make it proper value
	dp->output_type = EXYNOS_DISPLAY_TYPE_NONE;

	platform_set_drvdata(pdev, dp);
	mutex_init(&dp->audio.lock);
	INIT_WORK(&dp->audio.plugged_work, exynos_drm_dp_audio_plugged_work);

	/*
	 * Taken but not enabled: ungating at probe resets the SoC. Both are
	 * needed before the first register access -- DPOSC for the link and
	 * PCLK for its APB. The vendor DT names only DPOSC because their CAL
	 * layer drives PCLK off the Q-channel; under CCF an unclaimed PCLK
	 * just stays gated.
	 */
	dp->dposc = devm_clk_get(dp->dev, "dposc");
	if (IS_ERR(dp->dposc))
		return dev_err_probe(dp->dev, PTR_ERR(dp->dposc),
				     "Could not get dposc clock\n");
	dp->pclk = devm_clk_get(dp->dev, "pclk");
	if (IS_ERR(dp->pclk))
		return dev_err_probe(dp->dev, PTR_ERR(dp->pclk),
				     "Could not get pclk clock\n");

	dp_log_info(dev, "is successfully\n");

	ret = component_add(dev, &exynos_drm_dp_ops);
	if (ret)
		goto fail_probe;

	return 0;

fail_probe:
	dp_log_err(dev, "probe failed");
	devm_kfree(dev, dp);

	return ret;
}

static void
exynos_drm_dp_remove(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);

	drm_bridge_remove(&dp->bridge);

	component_del(&pdev->dev, &exynos_drm_dp_ops);

}

/*
 * The power domain does not turn off while the link is up, and the SoC hangs
 * after such a failure. The stream is off already, see exynos_drm_suspend(), so
 * park the link like after an unplug.
 */
static int exynos_drm_dp_suspend(struct device *dev)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *subdev = dp->subdev;

	if (!subdev)
		return 0;

	/* USB-C goes on reporting for a while, which must not start the link. */
	WRITE_ONCE(subdev->suspended, true);
	cancel_delayed_work_sync(&subdev->hpd_plug_work);
	cancel_delayed_work_sync(&subdev->hpd_unplug_work);
	cancel_delayed_work_sync(&subdev->hpd_irq_work);
	cancel_delayed_work_sync(&subdev->fec_check_work);

	exynos_drm_dp_stop(subdev);
	subdev->training_state = false;
	subdev->failed_trainings = 0;
	subdev->lost_trainings = 0;
	subdev->hpd_state = HPD_UNPLUG;

	return 0;
}

static int exynos_drm_dp_resume(struct device *dev)
{
	struct exynos_drm_dp *dp = dev_get_drvdata(dev);
	struct exynos_dp_subdev *subdev = dp->subdev;

	if (!subdev)
		return 0;

	WRITE_ONCE(subdev->suspended, false);

	/*
	 * Train the link again, once the USB-C side has connected AUX. The
	 * modeset that follows waits for this in exynos_drm_dp_enable().
	 */
	if (subdev->oob_plugged)
		queue_delayed_work(subdev->dp_wq, &subdev->hpd_plug_work,
				   msecs_to_jiffies(200));
	else
		/* It is gone, and the next one can be another display. */
		WRITE_ONCE(subdev->good_lanes, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(exynos_drm_dp_pm_ops, exynos_drm_dp_suspend,
				exynos_drm_dp_resume);

static const struct dp_dev_data exynos910_dp = {
	.version = V910,
};

static const struct of_device_id exynos_drm_dp_match[] = {
	{ .compatible = "samsung,exynos910-dp", .data = (void *)&exynos910_dp },
	{},
};
MODULE_DEVICE_TABLE(of, exynos_drm_dp_match);

struct platform_driver dp_driver = {
	.probe		= exynos_drm_dp_probe,
	.remove		= exynos_drm_dp_remove,
	.driver		= {
		.name	= DEV_NAME,
		.owner	= THIS_MODULE,
		.pm	= pm_sleep_ptr(&exynos_drm_dp_pm_ops),
		.of_match_table = exynos_drm_dp_match,
	},
};

MODULE_DESCRIPTION("Samsung Specific DisplayPort Driver");
MODULE_LICENSE("GPL v2");
