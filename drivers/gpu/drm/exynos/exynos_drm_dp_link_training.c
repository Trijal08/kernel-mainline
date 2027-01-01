// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Samsung ExynosAuto DRM Display Port Link_Training driver.
 *
 * Copyright (C) 2020 Samsung Electronics Co.Ltd
 */

#include <linux/err.h>
#include <linux/phy/phy.h>

#include "exynos_drm_dp.h"

/*
 * On gs301 the DP link drives no PHY of its own: the lanes belong to the
 * Synopsys USB-DP combo PHY that phy-exynos5-usbdrd owns, so the link rate,
 * the lane count and the per-lane drive levels are handed to it through the
 * phy framework. The dp_reg_phy_* writes alongside these calls target the
 * Samsung DP PHY this register layer was written for, which gs301 does not
 * have; with no phy_base mapped they land nowhere.
 *
 * SSC is left off, which exynos_dp_full_link_training() tells the sink.
 */
static void exynos_dp_phy_configure(struct exynos_dp_subdev *dp,
				    const struct exynos_dp_lt_info *lt,
				    bool set_rate, bool set_lanes,
				    bool set_voltages)
{
	union phy_configure_opts opts = { };
	int i, ret;

	if (!dp->phy)
		return;

	opts.dp.link_rate = drm_dp_bw_code_to_link_rate(lt->link_rate) / 100;
	opts.dp.lanes = lt->lane_cnt;
	opts.dp.set_rate = set_rate;
	opts.dp.set_lanes = set_lanes;
	opts.dp.set_voltages = set_voltages;

	for (i = 0; i < lt->lane_cnt && i < MAX_LANE_CNT; i++) {
		opts.dp.voltage[i] = lt->voltage_swing[i];
		opts.dp.pre[i] = lt->pre_emphasis[i] >> DP_TRAIN_PRE_EMPHASIS_SHIFT;
	}

	ret = phy_configure(dp->phy, &opts);
	if (ret)
		dp_log_err(dp->dev, "failed to configure DP phy: %d\n", ret);
}

static void exynos_dp_dump_symbol_error(struct exynos_dp_subdev *dp)
{
	int i;
	u8 info[MAX_LANE_CNT * 2] = {0, };
	unsigned int offset = DP_SINK_COUNT + 0x10;
	size_t size = sizeof(info);

	drm_dp_dpcd_read(&dp->aux, offset, info, size);
	for (i = 0; i < size; i = i + 2)
		dp_log_lt(dp, "SYMBOL_ERROR_COUNT(addr:%#4x), %02x, %02x\n",
			    offset, info[i], info[i + 1]);
};

/*
 * Take over the drive levels the sink asks for, within what the spec allows:
 * swing and pre-emphasis may not add up to more than level 3.
 * Return: true if any lane changed.
 */
static bool exynos_dp_adjust_levels(struct exynos_dp_lt_info *lt,
				    const u8 link_status[DP_LINK_STATUS_SIZE])
{
	bool changed = false;
	int i;

	for (i = 0; i < lt->lane_cnt; i++) {
		u8 swing = drm_dp_get_adjust_request_voltage(link_status, i);
		u8 pre = drm_dp_get_adjust_request_pre_emphasis(link_status, i);
		u8 max_pre = (DP_TRAIN_VOLTAGE_SWING_LEVEL_3 - swing) <<
			     DP_TRAIN_PRE_EMPHASIS_SHIFT;

		pre = min(pre, max_pre);
		changed |= swing != lt->voltage_swing[i] ||
			   pre != lt->pre_emphasis[i];
		lt->voltage_swing[i] = swing;
		lt->pre_emphasis[i] = pre;
	}

	return changed;
}

static void exynos_dp_set_phy_training_lane_set(struct exynos_dp_subdev *dp,
						u8 *dpcd_buf)
{
	struct exynos_dp_lt_info *lt = &dp->lt_info;
	int i;

	for (i = 0; i < lt->lane_cnt; i++) {
		u8 swing = lt->voltage_swing[i];
		u8 pre = lt->pre_emphasis[i] >> DP_TRAIN_PRE_EMPHASIS_SHIFT;

		dp_reg_set_phy_tune(dp->id, i, swing, pre);

		dpcd_buf[i] = swing | lt->pre_emphasis[i];
		if (swing == DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
			dpcd_buf[i] |= DP_TRAIN_MAX_SWING_REACHED;
		if (swing + pre == DP_TRAIN_VOLTAGE_SWING_LEVEL_3)
			dpcd_buf[i] |= DP_TRAIN_MAX_PRE_EMPHASIS_REACHED;
	}

	exynos_dp_phy_configure(dp, lt, false, false, true);
}

static void exynos_dp_dsc_prepare(struct exynos_dp_subdev *dp, bool enable)
{
	int ret;

	if (!drm_dp_sink_supports_dsc(dp->dsc_dpcd))
		return;

	ret = drm_dp_dpcd_writeb(&dp->aux, DP_DSC_ENABLE,
				enable ? DP_DECOMPRESSION_EN : 0);
	if (ret < 0) {
		dp_log_err(dp->dev,
				"Failed to %s sink decompression\n",
				enable ? "enable" : "disable");
		dp->dsc_dpcd[0] = 0; /* deactivate DSC/FEC capable */
		return;
	} else {
		dp_log_info(dp->dev,
				"Success to %s sink decompression\n",
				enable ? "enable" : "disable");
	}

	/* Set FEC ready of DP source device */
	if (drm_dp_sink_supports_fec(dp->fec_capable)) {
		/* Write 1 to clear the FEC_STATUS bit */
		drm_dp_dpcd_writeb(&dp->aux, DP_FEC_STATUS,
			DP_FEC_DECODE_EN_DETECTED | DP_FEC_DECODE_DIS_DETECTED);

		ret = drm_dp_dpcd_writeb(&dp->aux, DP_FEC_CONFIGURATION,
				enable ? DP_FEC_READY : 0);
		if (ret < 0) {
			dp_log_err(dp->dev,
				"Failed to %s sink fec\n",
				enable ? "enable" : "disable");
			return;
		}
		dp_log_info(dp->dev,
				"success to %s sink fec\n",
				enable ? "enable" : "disable");
		dp_reg_set_dsc_fec(dp->id, enable);
	}
}

static void exynos_dp_phy_init(struct exynos_dp_subdev *dp)
{
	u32 id = dp->id;
	u8 dpcd_val[2];

	dpcd_val[0] = dp->lt_info.link_rate;
	dpcd_val[1] = dp->lt_info.lane_cnt;

	dp_reg_phy_reset(id, 1);
	dp_reg_phy_init_setting(id);

	dp_reg_phy_set_link_bw(id, dpcd_val[0]);

	dp_reg_phy_mode_setting(id);

	dp_reg_set_lane_count(id, dpcd_val[1]);

	/* Retune the combo PHY's MPLLB and enable it; the lanes stay in P2. */
	exynos_dp_phy_configure(dp, &dp->lt_info, true, false, false);

	dp_log_lt(dp, "link_rate = %d Mbps, lane_cnt = %x\n",
			drm_dp_bw_code_to_link_rate(dpcd_val[0])/100, dpcd_val[1]);

	if (dp->lt_info.enhanced_frame_cap) {
		dp_reg_set_enhanced_mode(id, 1);
		dpcd_val[1] |= DP_ENHANCED_FRAME_CAP;
	}

	/* wait for 60us - Exynosauto9 DPTX PHY spec */
	udelay(60);

	dp_reg_phy_reset(id, 0);

	drm_dp_dpcd_write(&dp->aux, DP_LINK_BW_SET, dpcd_val, 2);

	dp_reg_wait_phy_pll_lock(id);

	/* The PCS has to run off the PHY's TX clock, not the OSC. */
	dp_reg_set_txclk(id, true);

	/*
	 * Only now is there a TX clock to align to, so this is where the vendor
	 * offers it to the PHY and powers the lanes out of P2.
	 */
	dp_reg_set_snps_tx_clk(id, dp->lt_info.lane_cnt);
	exynos_dp_phy_configure(dp, &dp->lt_info, false, true, false);
	dp_reg_set_snps_tx_data_en(id, dp->lt_info.lane_cnt);

	dp_log_lt(dp, "GFMUX status %#x\n", dp_reg_get_gfmux_status(id));

	dp_reg_set_training_pattern(id, TRAINING_PATTERN_1);

	dpcd_val[0] = DP_LINK_SCRAMBLING_DISABLE | DP_TRAINING_PATTERN_1;
	drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET, dpcd_val[0]);
}

static int exynos_dp_reduced_link_rate(u8 link_rate, u8 test_mode)
{
	if (test_mode == DEBUG_LT_BW_NO_STEPDOWN)
		link_rate = DP_LINK_BW_1_62;

	switch (link_rate) {
	case DP_LINK_BW_8_1:
		return DP_LINK_BW_5_4;
	case DP_LINK_BW_5_4:
		return DP_LINK_BW_2_7;
	case DP_LINK_BW_2_7:
		return DP_LINK_BW_1_62;
	case DP_LINK_BW_1_62:
	default:
		return -EINVAL;
	}
}

static bool exynos_drm_dp_get_lt_info(struct exynos_dp_subdev *dp)
{
	int link_rate;
	u8 lane_cnt = drm_dp_max_lane_count(dp->dpcd);
	u8 enhanced_frame_cap;

	link_rate = dp->dpcd[DP_MAX_LINK_RATE];
	lane_cnt = min(lane_cnt, dp->lt_info.max_link_lane);
	/* A dock that keeps USB3 up leaves two lanes; the PHY knows. */
	if (dp->phy && phy_get_bus_width(dp->phy))
		lane_cnt = min_t(u8, lane_cnt, phy_get_bus_width(dp->phy));

	if (!link_rate || !lane_cnt)
		return false;

	if (dp->dp_debug.debug_lt == DEBUG_LT_BW_LOWER) {
		link_rate = exynos_dp_reduced_link_rate(link_rate, dp->dp_debug.debug_lt);

		if (link_rate < 0)
			return false;
	}

	if (!exynos_dp_mst_cap(dp))
		enhanced_frame_cap = drm_dp_enhanced_frame_cap(dp->dpcd);
	else
		enhanced_frame_cap = 0;

	dp->lt_info.link_rate = (u8)link_rate;
	dp->lt_info.lane_cnt = lane_cnt;
	dp->lt_info.enhanced_frame_cap = enhanced_frame_cap;

	return true;
}

/*
 * About retry times.
 * The DP 1.4 spec defines retry times in Figure 3-20 : Clock Recovery Sequence of Link Training.
 * Any one of the following true: - LANEx_CR_DONE?
 * #1: Maximum voltage swing reached?
 * #2: AUX w/o LANEx_CR_DONE with the same ADJ_REQ 'five times'? - voltage_retry_no
 * #3: AUX_ACK w/o LANEx_CR_DONE '10 times'? - cr_retry_no
 * LT_CR_RETRY_CNT = Clock Recovery Retry
 * LT_VS_RETRY_CNT = Voltage_Swing Retry
 */
#define LT_CR_RETRY_CNT	10
#define LT_VS_RETRY_CNT	5
/* Return: 1 if it worked, 0 if not, or an error if the sink does not answer. */
static int
exynos_drm_dp_lt_clock_recovery(struct exynos_dp_subdev *dp)
{
	struct exynos_dp_lt_info *lt = &dp->lt_info;
	struct device *dev = dp->dev;
	u8 link_status[DP_LINK_STATUS_SIZE];
	u8 dpcd_buf[MAX_LANE_CNT] = {0, };
	int same_level = 0;
	bool max_swing;
	int retry, i, ret;

	dp_log_lt(dp, "Start Clock Recovery(CR)\n");

	memset(lt->voltage_swing, 0, sizeof(lt->voltage_swing));
	memset(lt->pre_emphasis, 0, sizeof(lt->pre_emphasis));

	for (retry = 0; retry < LT_CR_RETRY_CNT; retry++) {
		exynos_dp_set_phy_training_lane_set(dp, dpcd_buf);

		dp_log_dbg(dev, "(CR) Try TRAINING_LANEx_SET: %*ph\n",
			   MAX_LANE_CNT, dpcd_buf);
		drm_dp_dpcd_write(&dp->aux, DP_TRAINING_LANE0_SET, dpcd_buf,
				  lt->lane_cnt);

		drm_dp_link_train_clock_recovery_delay(&dp->aux, dp->dpcd);

		ret = drm_dp_dpcd_read_link_status(&dp->aux, link_status);
		if (ret < 0)
			return ret;

		if (drm_dp_clock_recovery_ok(link_status, lt->lane_cnt)) {
			dp_log_lt(dp, "LANE_CR_DONE - TRAINING_LANEx_SET : %*ph\n",
				    MAX_LANE_CNT, dpcd_buf);
			return 1;
		}

		max_swing = false;
		for (i = 0; i < lt->lane_cnt; i++)
			max_swing |= lt->voltage_swing[i] ==
				     DP_TRAIN_VOLTAGE_SWING_LEVEL_3;
		if (max_swing)
			break;

		if (exynos_dp_adjust_levels(lt, link_status))
			same_level = 0;
		else if (++same_level == LT_VS_RETRY_CNT)
			break;
	}

	dp_log_lt(dp, "LANE_CR_FAIL after %d tries, TRAINING_LANEx_SET: %*ph\n",
		    retry, MAX_LANE_CNT, dpcd_buf);
	return 0;
}

static u8
exynos_drm_dp_lt_training_pattern(struct exynos_dp_subdev *dp)
{
	struct device *dev = dp->dev;
	u32 id = dp->id;
	u8 link_rate = dp->dpcd[DP_MAX_LINK_RATE];

	if (drm_dp_tps4_supported(dp->dpcd) && link_rate == DP_LINK_BW_8_1) {
		dp_reg_set_training_pattern(id, TRAINING_PATTERN_4);
		dp_log_dbg(dev, "TPS4_supported\n");
		return DP_TRAINING_PATTERN_4;
	}

	if (drm_dp_tps3_supported(dp->dpcd) && link_rate >= DP_LINK_BW_5_4) {
		dp_reg_set_training_pattern(id, TRAINING_PATTERN_3);
		dp_log_dbg(dev, "TPS3_supported\n");
		return DP_TRAINING_PATTERN_3;
	}

	dp_reg_set_training_pattern(id, TRAINING_PATTERN_2);
	dp_log_dbg(dev, "TPS2_supported\n");
	return DP_TRAINING_PATTERN_2;
}

#define EQ_RETRY_CNT	5
/* Return: as exynos_drm_dp_lt_clock_recovery() */
static int
exynos_drm_dp_lt_equalization(struct exynos_dp_subdev *dp)
{
	struct device *dev = dp->dev;
	struct exynos_dp_lt_info *lt_info = &dp->lt_info;

	u8 link_status[DP_LINK_STATUS_SIZE];
	u8 lane_cnt = dp->lt_info.lane_cnt;
	u8 dpcd_buf[MAX_LANE_CNT] = {0, };
	u8 training_pattern;

	int eq_retry_no, ret;
	bool cr_done, eq_done;

	training_pattern = exynos_drm_dp_lt_training_pattern(dp);

	dp_log_lt(dp, "Start Equalization(EQ) - TPS%d supported\n",
			(training_pattern > DP_TRAINING_PATTERN_3) ? 4 : training_pattern);

	if (training_pattern != DP_TRAINING_PATTERN_4)
		training_pattern |= DP_LINK_SCRAMBLING_DISABLE;

	drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET, training_pattern);

	for (eq_retry_no = 0; eq_retry_no < EQ_RETRY_CNT; eq_retry_no++) {

		exynos_dp_set_phy_training_lane_set(dp, dpcd_buf);

		dp_log_dbg(dev, "(EQ) Try TRAINING_LANEx_SET: %02x %02x %02x %02x\n",
				dpcd_buf[0], dpcd_buf[1], dpcd_buf[2], dpcd_buf[3]);
		drm_dp_dpcd_write(&dp->aux, DP_TRAINING_LANE0_SET, dpcd_buf, lane_cnt);

		drm_dp_link_train_channel_eq_delay(&dp->aux, dp->dpcd);

		ret = drm_dp_dpcd_read_link_status(&dp->aux, link_status);
		if (ret < 0)
			return ret;

		cr_done = drm_dp_clock_recovery_ok(link_status, lane_cnt);

		if (!cr_done) {
			dp_log_lt(dp, "LANE_CR_FAIL in LT_EQ\n");
			goto LT_EQ_FAIL;
		}

		eq_done = drm_dp_channel_eq_ok(link_status, lane_cnt);

		if (cr_done && eq_done)
			goto LT_EQ_DONE;

		dp_log_lt(dp, "(EQ) LINK_STATUS: %02x %02x %02x %02x %02x %02x\n",
			    link_status[0], link_status[1], link_status[2],
			    link_status[3], link_status[4], link_status[5]);

		exynos_dp_dump_symbol_error(dp);

		exynos_dp_adjust_levels(lt_info, link_status);
	}

	dp_log_lt(dp, "LANE_EQ_FAIL, Maximum Retry %d times\n", eq_retry_no);

LT_EQ_FAIL:
	dp_log_lt(dp, "TRAINING_LANEx_SET: %02x %02x %02x %02x\n",
			dpcd_buf[0], dpcd_buf[1], dpcd_buf[2], dpcd_buf[3]);
	return 0;

LT_EQ_DONE:
	dp_log_lt(dp, "LANE_EQ_DONE - TRAINING_LANEx_SET: %02x %02x %02x %02x\n",
			dpcd_buf[0], dpcd_buf[1], dpcd_buf[2], dpcd_buf[3]);
	return 1;
}

static bool exynos_dp_link_training_skip_reduce_bw_parse(struct device *dev)
{
	return of_property_read_bool(dev->of_node,
			"samsung,lt_skip_reduce_bw");
}

/* every link rate, on four lanes, then on two and on one */
#define LT_RETRY_CNT	12
/**
 * @cnotice
 * @prdcode
 * @unit_name{Exynos_dp_drv}
 * @purpose Operate DP Full link training with RX
 * @logic Operate DP Full link training with DP RX
 * @params
 * @param{in, dp, struct* ::exynos_dp_subdev, None}
 * @endparam
 * @retval{ret, int, 0, <= 0, < 0}
 */
static int exynos_dp_full_link_training(struct exynos_dp_subdev *dp, bool fec_ready)
{
	struct device *dev = dp->dev;
	struct exynos_drm_dp *drm_dp = dev_get_drvdata(dev);
	u32 id = dp->id;
	int lt_retry_cnt;
	int max_link_rate;
	int link_rate;
	int ret;
	bool debug_lt =
		((dp->dp_debug.debug_lt == DEBUG_LT_FAIL_FIXED_BW) ||
		 (dp->dp_debug.debug_lt == DEBUG_LT_FAIL_TRY_BW_DOWN)) ? true : false;
	bool cr_done = false;
	bool eq_done = false;
	bool lt_done = false;
	/* DP_DOWNSPREAD_CTRL, and the channel coding that comes after it */
	u8 spread_coding[] = { 0, DP_SET_ANSI_8B10B };

	if (!dp->hpd_state) {
		dp_log_err(dev, "HPD is Low in Full Link Training\n");
		return -EBUSY;
	}

	if (!exynos_drm_dp_get_lt_info(dp)) {
		dp_log_err(dev, "Invalid values of link_rate(%x) or lane_cnt(%x)\n",
				dp->dpcd[DP_MAX_LINK_RATE], drm_dp_max_lane_count(dp->dpcd));
		return -EINVAL;
	}
	max_link_rate = dp->lt_info.link_rate;
	dp_log_lt(dp, "Start Full Link Training + : DP_REV%02x\n", dp->dpcd[DP_DPCD_REV]);

	/*
	 * This is work-around code when using DP MST serializer.
	 * Link-training succedds only in SST mode in DP MST with TPS4.
	 * Added this sequence for Link-Training called by HPD_IRQ event.
	 */
	if (drm_dp_tps4_supported(dp->dpcd))
		dp_reg_set_mst_en(id, 0);

	drm_dp_dpcd_write(&dp->aux, DP_DOWNSPREAD_CTRL, spread_coding,
			  sizeof(spread_coding));

	for (lt_retry_cnt = 0; lt_retry_cnt < LT_RETRY_CNT; lt_retry_cnt++) {
		/*
		 * hpd_state does not tell: the work for the unplug waits for
		 * this one to end. So does the suspend.
		 */
		if (!READ_ONCE(dp->oob_plugged) || READ_ONCE(dp->suspended)) {
			dp_log_err(dev, "the training was called off\n");
			return -ENODEV;
		}

		eq_done = false;
		exynos_dp_phy_init(dp);
		if (fec_ready) {
			ret = drm_dp_dpcd_write_byte(&dp->aux, DP_FEC_CONFIGURATION,
						     DP_FEC_READY);
			if (ret)
				return ret;
			dp_reg_set_dsc_fec(dp->id, true);
		}


		ret = exynos_drm_dp_lt_clock_recovery(dp);
		cr_done = ret > 0;

		if (cr_done) {
			ret = exynos_drm_dp_lt_equalization(dp);
			eq_done = ret > 0;
			if (eq_done && !debug_lt)
				goto LINK_TRAINING_END;
		}

		/* Another rate does not help a sink that does not answer. */
		if (ret < 0) {
			dp_log_err(dev, "cannot read the link status, %d\n", ret);
			goto LINK_TRAINING_END;
		}

		if (exynos_dp_link_training_skip_reduce_bw_parse(dev) ||
			(drm_dp->skip_messaging_aux_client == SKIP_MSG_AUX_CLIENT) ||
			(dp->dp_debug.debug_lt == DEBUG_LT_FAIL_FIXED_BW))
			goto LINK_TRAINING_END;

		link_rate = exynos_dp_reduced_link_rate(dp->lt_info.link_rate, dp->dp_debug.debug_lt);

		if (link_rate >= 0) {
			dp->lt_info.link_rate = link_rate;
		} else if (dp->lt_info.lane_cnt > 1) {
			/* A cable can have lost a pair: try without it. */
			dp->lt_info.lane_cnt /= 2;
			dp->lt_info.link_rate = max_link_rate;
		} else {
			goto LINK_TRAINING_END;
		}
	}

LINK_TRAINING_END:
	lt_done = cr_done && eq_done && !debug_lt;
	dp_log_lt(dp, "%s Full Link Training -\n", lt_done ? "Finished" : "Failed");
	/* Stop sending a training pattern before the sink stops expecting one. */
	dp_reg_set_training_pattern(dp->id, NORAMAL_DATA);
	ret = drm_dp_dpcd_writeb(&dp->aux, DP_TRAINING_PATTERN_SET, 0);
	if (fec_ready && lt_done && ret != 1)
		return ret < 0 ? ret : -EIO;

	return lt_done ? 0 : -EINVAL;
}

int exynos_drm_dp_retrain_for_fec(struct exynos_dp_subdev *dp)
{
	u8 rate, lanes;
	int ret = -ENOLINK;

	mutex_lock(&dp->lock);
	rate = dp->lt_info.link_rate;
	lanes = dp->lt_info.lane_cnt;
	if (READ_ONCE(dp->training_state) && READ_ONCE(dp->hpd_state) == HPD_PLUG &&
	    rate && lanes) {
		ret = exynos_dp_full_link_training(dp, true);
		if (!ret) {
			WRITE_ONCE(dp->good_rate, dp->lt_info.link_rate);
			WRITE_ONCE(dp->good_lanes, dp->lt_info.lane_cnt);
			/* The atomic PPS was checked for the original link. */
			if (rate != dp->lt_info.link_rate || lanes != dp->lt_info.lane_cnt)
				ret = -ENOLINK;
		}
	}
	mutex_unlock(&dp->lock);

	return ret;
}

static void exynos_dp_mst_configure(struct exynos_dp_subdev *dp, bool is_mst)
{
	struct device *dev = dp->dev;

	if (dp->mst_config && is_mst)
		dp->mst_config(dev, is_mst);
	dp_log_lt(dp, "DP link use %s protocol\n", is_mst ? "MST" : "SST");
}

static int exynos_dp_get_dpcd_receiver_capability(struct exynos_dp_subdev *dp)
{
	struct device_node *np = dp->dev->of_node;
	int ret = 0;

	ret = drm_dp_read_dpcd_caps(&dp->aux, dp->dpcd);
	if (ret < 0)
		return ret;

	if (dp->dp_debug.debug_lt == DEBUG_LT_DPCD_READ_FAIL)
		return -EBUSY;

	WRITE_ONCE(dp->vsc_colorimetry,
		   drm_dp_vsc_sdp_supported(&dp->aux, dp->dpcd));
	/* clear first before read */
	memset(dp->dsc_dpcd, 0, sizeof(dp->dsc_dpcd));
	memset(dp->dsc_branch_dpcd, 0, sizeof(dp->dsc_branch_dpcd));
	dp->fec_capable = 0;
	/* DSC and FEC DPCD if DP rev >= 1.4 but some MST_HUB uses 1.2 */
	if (dp->dpcd[DP_DPCD_REV] >= DP_DPCD_REV_12) {
		dp->force_dsc_dis =
			of_property_read_bool(np, "samsung,force-dsc-dis");
		dp->mst_dsc_en =
			of_property_read_bool(np, "samsung,mst-dsc-en");
		/* skip read DSC capability */
		if (dp->force_dsc_dis)
			return ret;

		if (drm_dp_dpcd_read_data(&dp->aux, DP_DSC_SUPPORT, dp->dsc_dpcd,
					 sizeof(dp->dsc_dpcd)))
			memset(dp->dsc_dpcd, 0, sizeof(dp->dsc_dpcd));
		if (drm_dp_is_branch(dp->dpcd) && dp->dpcd[DP_DPCD_REV] >= 0x14 &&
		    drm_dp_dpcd_read_data(&dp->aux, DP_DSC_BRANCH_OVERALL_THROUGHPUT_0,
					 dp->dsc_branch_dpcd, sizeof(dp->dsc_branch_dpcd)))
			memset(dp->dsc_branch_dpcd, 0, sizeof(dp->dsc_branch_dpcd));
		if (drm_dp_dpcd_read_byte(&dp->aux, DP_FEC_CAPABILITY, &dp->fec_capable))
			dp->fec_capable = 0;
	}
	return ret;
}

static void exynos_dp_read_sst_tmds_limit(struct exynos_dp_subdev *dp)
{
	u8 ports[DP_MAX_DOWNSTREAM_PORTS];
	int clock = 0;
	int ret;

	/* Use a reported limit, rather than a default for legacy adapters. */
	if (!drm_dp_is_branch(dp->dpcd) ||
	    !(dp->dpcd[DP_DOWNSTREAMPORT_PRESENT] & DP_DETAILED_CAP_INFO_AVAILABLE))
		return;

	ret = drm_dp_read_downstream_info(&dp->aux, dp->dpcd, ports);
	if (!ret && drm_dp_downstream_is_type(dp->dpcd, ports, DP_DS_PORT_TYPE_HDMI) &&
	    !drm_dp_get_pcon_max_frl_bw(dp->dpcd, ports))
		clock = drm_dp_downstream_max_tmds_clock(dp->dpcd, ports, NULL);

	WRITE_ONCE(dp->sst_max_tmds_clock, clock);
	dp_log_kms(dp->dev, "SST adapter TMDS limit: %d kHz (AUX result %d)\n",
		   clock, ret);
}

/**
 * @cnotice
 * @prdcode
 * @unit_name{Exynos_dp_drv}
 * @purpose DP link training
 * @logic Check the HPD state and disable DP irq<br>
 * and than running the DP link_training<br>
 * If the link_training is successful and in MST mode, excute MST opeation.
 * @params
 * @param{in, dp, struct* ::exynos_dp_subdev, None}
 * @endparam
 * @retval{ret, int, 0, <= 0, < 0}
 */
int exynos_drm_dp_link_training(struct exynos_dp_subdev *dp)
{
	struct device *dev = dp->dev;
	bool is_mst;
	int ret = 0;

	if (!dp->hpd_state) {
		dp_log_lt(dp, "hpd is low in link training\n");
		return 0;
	}

	WRITE_ONCE(dp->sst_max_tmds_clock, 0);
	dp_log_lt(dp, "exynos_drm_dp_link_training\n");
	dp_reg_set_plug_interrupt(dp->id, 0);

	dp_log_lt(dp, "exynos_drm_dp_link_training1\n");

	ret = exynos_dp_get_dpcd_receiver_capability(dp);

	if (ret < 0) {
		dp_log_err(dev, "DPCD read error(ret=%d)\n", ret);
		goto LT_END;
	}

	ret = drm_dp_link_power_up(&dp->aux, dp->dpcd[DP_DPCD_REV]);
	if (ret < 0)
		dp_log_err(dev, "cannot wake the sink, %d\n", ret);

	dp_log_lt(dp, "exynos_drm_dp_link_training2\n");
	mutex_lock(&dp->lock);
	ret = exynos_dp_full_link_training(dp, false);
	mutex_unlock(&dp->lock);

	if (ret < 0) {
		exynos_drm_dp_dpcd_status_dump(dp);
		goto LT_END;
	}
	WRITE_ONCE(dp->good_lanes, dp->lt_info.lane_cnt);
	WRITE_ONCE(dp->good_rate, dp->lt_info.link_rate);

	is_mst = exynos_dp_mst_cap(dp);
	/*
	 * Keep external DP DSC disabled until the compressed stream is
	 * validated. Testing on Pixel 9 saw HPD drop with both one and two
	 * slices, while uncompressed output remained stable.
	 */
	exynos_dp_dsc_prepare(dp, !exynos_dp_uses_atomic_stream_config());
	dp_log_lt(dp, "exynos_drm_dp_link_training3\n");

	if (is_mst) {
		exynos_drm_dp_set_normal_data(dp);

		drm_dp_dpcd_read(&dp->aux, DP_DOWNSTREAM_PORT_0,
				dp->downstream_ports,
				sizeof(dp->downstream_ports));
		dp_reg_set_mst_en(dp->id, 1);
	} else if (exynos_dp_uses_atomic_stream_config()) {
		exynos_dp_read_sst_tmds_limit(dp);
	}

	if (dp->hpd_state == HPD_CHECK)
		exynos_dp_mst_configure(dp, is_mst);

LT_END:
	dp_reg_set_plug_interrupt(dp->id, 1);
	return ret;
}

