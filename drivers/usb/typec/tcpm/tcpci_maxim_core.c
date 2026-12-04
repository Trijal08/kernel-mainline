// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2020 - 2022, Google LLC
 *
 * MAXIM TCPCI based TCPC driver
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/pd.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>

#include "tcpci_maxim.h"

#define PD_ACTIVITY_TIMEOUT_MS				10000

/*
 * On these boards the connector's SBU pair is shared between DP AUX and the
 * SoC's debug UART, and the switch inside the TCPC can only be on one of them.
 * The driver's job is DP, so it parks the switch whenever DP is not up -- which
 * silently disconnects a serial console the bootloader had working.
 *
 * Setting this keeps the pair on the UART and stops the driver touching the
 * switch at all, giving up DP AUX in exchange for a console that survives into
 * userspace.  That is the right trade while bringing up suspend, where the
 * console is the only way to see a hang, and the wrong one otherwise, so it is
 * off by default and deliberately not writable at runtime: nothing re-routes
 * the switch on a later change.
 */
bool max_tcpci_conf_sbu;
module_param_named(conf_sbu, max_tcpci_conf_sbu, bool, 0444);
MODULE_PARM_DESC(conf_sbu, "Keep the SBU pair on the debug UART (disables DP AUX)");
static bool max_tcpci_contaminant = true;
module_param_named(contaminant_detection, max_tcpci_contaminant, bool, 0444);
MODULE_PARM_DESC(contaminant_detection, "Run the CC/SBU contaminant (water) check when CC looks open");

/*
 * Accept the name the vendor driver used for the same knob, so a command line
 * written for it keeps working.  Only built-in builds see this; a modular build
 * takes tcpci_maxim.conf_sbu.
 */
static int __init max_tcpci_conf_sbu_setup(char *str)
{
	return kstrtobool(str, &max_tcpci_conf_sbu) ? 0 : 1;
}
__setup("tcpci_max77759.conf_sbu=", max_tcpci_conf_sbu_setup);

#define TCPC_VENDOR_ALERT				0x80
#define TCPC_VENDOR_USBSW_CTRL				0x93
#define TCPC_VENDOR_USBSW_CTRL_ENABLE_USB_DATA		0x9
#define TCPC_VENDOR_USBSW_CTRL_DISABLE_USB_DATA		0

#define TCPC_RECEIVE_BUFFER_COUNT_OFFSET		0
#define TCPC_RECEIVE_BUFFER_FRAME_TYPE_OFFSET		1
#define TCPC_RECEIVE_BUFFER_RX_BYTE_BUF_OFFSET		2

/*
 * LongMessage not supported, hence 32 bytes for buf to be read from RECEIVE_BUFFER.
 * DEVICE_CAPABILITIES_2.LongMessage = 0, the value in READABLE_BYTE_COUNT reg shall be
 * less than or equal to 31. Since, RECEIVE_BUFFER len = 31 + 1(READABLE_BYTE_COUNT).
 */
#define TCPC_RECEIVE_BUFFER_LEN				32

static const struct regmap_range max_tcpci_tcpci_range[] = {
	regmap_reg_range(0x00, 0x95)
};

static const struct regmap_access_table max_tcpci_tcpci_write_table = {
	.yes_ranges = max_tcpci_tcpci_range,
	.n_yes_ranges = ARRAY_SIZE(max_tcpci_tcpci_range),
};

static const struct regmap_config max_tcpci_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x95,
	.wr_table = &max_tcpci_tcpci_write_table,
};

static struct max_tcpci_chip *tdata_to_max_tcpci(struct tcpci_data *tdata)
{
	return container_of(tdata, struct max_tcpci_chip, data);
}

static void max_tcpci_init_regs(struct max_tcpci_chip *chip)
{
	u16 alert_mask = 0;
	int ret;

	ret = max_tcpci_write16(chip, TCPC_ALERT, 0xffff);
	if (ret < 0) {
		dev_err(chip->dev, "Error writing to TCPC_ALERT ret:%d\n", ret);
		return;
	}

	ret = max_tcpci_write16(chip, TCPC_VENDOR_ALERT, 0xffff);
	if (ret < 0) {
		dev_err(chip->dev, "Error writing to TCPC_VENDOR_ALERT ret:%d\n", ret);
		return;
	}

	ret = max_tcpci_write8(chip, TCPC_ALERT_EXTENDED, 0xff);
	if (ret < 0) {
		dev_err(chip->dev, "Unable to clear TCPC_ALERT_EXTENDED ret:%d\n", ret);
		return;
	}

	/* Enable VSAFE0V detection */
	ret = max_tcpci_write8(chip, TCPC_EXTENDED_STATUS_MASK, TCPC_EXTENDED_STATUS_VSAFE0V);
	if (ret < 0) {
		dev_err(chip->dev, "Unable to unmask TCPC_EXTENDED_STATUS_VSAFE0V ret:%d\n", ret);
		return;
	}

	/* Vconn Over Current Protection */
	ret = max_tcpci_write8(chip, TCPC_FAULT_STATUS_MASK, TCPC_FAULT_STATUS_MASK_VCONN_OC);
	if (ret < 0)
		return;

	alert_mask = (TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_DISCARDED |
		      TCPC_ALERT_TX_FAILED | TCPC_ALERT_RX_HARD_RST |
		      TCPC_ALERT_RX_STATUS | TCPC_ALERT_POWER_STATUS |
		      TCPC_ALERT_CC_STATUS |
		      TCPC_ALERT_EXTND | TCPC_ALERT_EXTENDED_STATUS |
		      TCPC_ALERT_VBUS_DISCNCT | TCPC_ALERT_RX_BUF_OVF |
		      TCPC_ALERT_FAULT);

	ret = max_tcpci_write16(chip, TCPC_ALERT_MASK, alert_mask);
	if (ret < 0) {
		dev_err(chip->dev,
			"Error enabling TCPC_ALERT: TCPC_ALERT_MASK write failed ret:%d\n", ret);
		return;
	}

	/* Enable vbus voltage monitoring and voltage alerts */
	ret = max_tcpci_write8(chip, TCPC_POWER_CTRL, 0);
	if (ret < 0) {
		dev_err(chip->dev, "Error writing to TCPC_POWER_CTRL ret:%d\n", ret);
		return;
	}

	ret = max_tcpci_write8(chip, TCPC_ALERT_EXTENDED_MASK, TCPC_SINK_FAST_ROLE_SWAP);
	if (ret < 0)
		return;
}

static void process_rx(struct max_tcpci_chip *chip, u16 status)
{
	struct pd_message msg;
	u8 count, frame_type, rx_buf[TCPC_RECEIVE_BUFFER_LEN];
	int ret, payload_index;
	u8 *rx_buf_ptr;
	enum tcpm_transmit_type rx_type;

	/*
	 * READABLE_BYTE_COUNT: Indicates the number of bytes in the RX_BUF_BYTE_x registers
	 * plus one (for the RX_BUF_FRAME_TYPE) Table 4-36.
	 * Read the count and frame type.
	 */
	ret = regmap_raw_read(chip->data.regmap, TCPC_RX_BYTE_CNT, rx_buf, 2);
	if (ret < 0) {
		dev_err(chip->dev, "TCPC_RX_BYTE_CNT read failed ret:%d\n", ret);
		return;
	}

	count = rx_buf[TCPC_RECEIVE_BUFFER_COUNT_OFFSET];
	frame_type = rx_buf[TCPC_RECEIVE_BUFFER_FRAME_TYPE_OFFSET];

	switch (frame_type) {
	case TCPC_RX_BUF_FRAME_TYPE_SOP1:
		rx_type = TCPC_TX_SOP_PRIME;
		break;
	case TCPC_RX_BUF_FRAME_TYPE_SOP:
		rx_type = TCPC_TX_SOP;
		break;
	default:
		rx_type = TCPC_TX_SOP;
		break;
	}

	if (count == 0 || (frame_type != TCPC_RX_BUF_FRAME_TYPE_SOP &&
	    frame_type != TCPC_RX_BUF_FRAME_TYPE_SOP1)) {
		max_tcpci_write16(chip, TCPC_ALERT, TCPC_ALERT_RX_STATUS);
		dev_err(chip->dev, "%s\n", count ==  0 ? "error: count is 0" :
			"error frame_type is not SOP/SOP'");
		return;
	}

	if (count > sizeof(struct pd_message) + 1 ||
	    count + 1 > TCPC_RECEIVE_BUFFER_LEN) {
		dev_err(chip->dev, "Invalid TCPC_RX_BYTE_CNT %d\n", count);
		return;
	}

	/*
	 * Read count + 1 as RX_BUF_BYTE_x is hidden and can only be read through
	 * TCPC_RX_BYTE_CNT
	 */
	count += 1;
	ret = regmap_raw_read(chip->data.regmap, TCPC_RX_BYTE_CNT, rx_buf, count);
	if (ret < 0) {
		dev_err(chip->dev, "Error: TCPC_RX_BYTE_CNT read failed: %d\n", ret);
		return;
	}

	rx_buf_ptr = rx_buf + TCPC_RECEIVE_BUFFER_RX_BYTE_BUF_OFFSET;
	msg.header = cpu_to_le16(*(u16 *)rx_buf_ptr);
	rx_buf_ptr = rx_buf_ptr + sizeof(msg.header);

	if (count < TCPC_RECEIVE_BUFFER_RX_BYTE_BUF_OFFSET + sizeof(msg.header) +
		    pd_header_cnt_le(msg.header) * sizeof(msg.payload[0])) {
		max_tcpci_write16(chip, TCPC_ALERT, TCPC_ALERT_RX_STATUS);
		dev_err(chip->dev, "Invalid TCPC_RX_BYTE_CNT %d for header cnt %d\n",
			count, pd_header_cnt_le(msg.header));
		return;
	}

	for (payload_index = 0; payload_index < pd_header_cnt_le(msg.header); payload_index++,
	     rx_buf_ptr += sizeof(msg.payload[0]))
		msg.payload[payload_index] = cpu_to_le32(*(u32 *)rx_buf_ptr);

	/*
	 * Read complete, clear RX status alert bit.
	 * Clear overflow as well if set.
	 */
	ret = max_tcpci_write16(chip, TCPC_ALERT,
				TCPC_ALERT_RX_STATUS | (status & TCPC_ALERT_RX_BUF_OVF));
	if (ret < 0)
		return;

	tcpm_pd_receive(chip->port, &msg, rx_type);
}

static int get_vbus_regulator_handle(struct max_tcpci_chip *chip)
{
	if (IS_ERR_OR_NULL(chip->vbus_reg)) {
		chip->vbus_reg = devm_regulator_get_exclusive(chip->dev,
							      "vbus");
		if (IS_ERR_OR_NULL(chip->vbus_reg)) {
			/* The charger may probe later, the next user tries again */
			if (PTR_ERR(chip->vbus_reg) != -EPROBE_DEFER)
				dev_err(chip->dev,
					"Failed to get vbus regulator handle\n");
			return -ENODEV;
		}
	}

	return 0;
}

/*
 * tVBUSON: the longest a source may take to bring VBUS up to vSafe5V. The
 * wait below is bounded by it, and 4.75V is what the sink is entitled to
 * measure at the connector once the rail is up.
 */
#define MAX_TCPCI_VBUS_ON_TIMEOUT_MS	275
#define MAX_TCPCI_VBUS_ON_POLL_MS	5
#define MAX_TCPCI_VSAFE5V_MIN_MV	4750

static void max_tcpci_sourcing_vbus_work(struct work_struct *work)
{
	struct max_tcpci_chip *chip = container_of(work, struct max_tcpci_chip,
						   sourcing_vbus_work);
	unsigned long timeout;
	int mv = 0;
	int ret;
	u16 raw;

	/*
	 * tcpm takes this notification as "the rail is up" and starts sourcing
	 * capabilities over it, so it must not be raised while the boost is
	 * still ramping: the partner browns out mid-attach, and the heavier it
	 * loads the rail the more certainly it does. The external boost cannot
	 * report readiness itself, but it feeds the connector's VBUS pin and
	 * the TCPC's own monitor can see that, so wait until the pin measures
	 * vSafe5V before saying so.
	 */
	timeout = jiffies + msecs_to_jiffies(MAX_TCPCI_VBUS_ON_TIMEOUT_MS);
	for (;;) {
		ret = max_tcpci_read16(chip, TCPC_VBUS_VOLTAGE, &raw);
		if (ret < 0) {
			dev_warn(chip->dev, "sourcing VBUS: cannot measure: %d\n",
				 ret);
			break;
		}

		mv = (raw & TCPC_VBUS_VOLTAGE_MASK) * TCPC_VBUS_VOLTAGE_LSB_MV;
		if (mv >= MAX_TCPCI_VSAFE5V_MIN_MV)
			break;

		if (!time_before(jiffies, timeout)) {
			dev_warn(chip->dev,
				 "sourcing VBUS: only %d mV after %d ms\n",
				 mv, MAX_TCPCI_VBUS_ON_TIMEOUT_MS);
			break;
		}

		/*
		 * Only bail if tcpm has since asked us to stop sourcing, in
		 * which case it is no longer waiting for this and the
		 * notification is stale. Anything else must still be answered:
		 * tcpm arms PD_T_PS_SOURCE_ON on entering SRC_ATTACHED and
		 * falls back to SRC_UNATTACHED if this call never lands, so
		 * swallowing it makes the port attach and detach forever.
		 */
		if (!READ_ONCE(chip->vbus_enabled))
			return;

		msleep(MAX_TCPCI_VBUS_ON_POLL_MS);
	}

	/*
	 * Announced even when the rail never came up: a source that cannot
	 * reach vSafe5V is a hardware fault, and withholding this would turn
	 * it into a silent failure to attach rather than a logged one.
	 */
	tcpm_sourcing_vbus(chip->port);
}

static void max_tcpci_cancel_sourcing_vbus_work(void *data)
{
	cancel_work_sync(data);
}

static int max_tcpci_set_vbus(struct tcpci *tcpci, struct tcpci_data *tdata, bool source, bool sink)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(tdata);
	int ret;

	if (source && sink) {
		dev_err(chip->dev, "Both source and sink set\n");
		return -EINVAL;
	}

	ret = get_vbus_regulator_handle(chip);
	if (ret) {
		/*
		 * Regulator is not necessary for sink only applications. Return
		 * success in cases where sink mode is being modified.
		 */
		return source ? ret : 1;
	}

	/*
	 * Track our own enable state rather than probing the regulator. Its
	 * is_enabled reports the hardware - the TCPC's EXT_BST_EN readback -
	 * while the core counts users, and gating enable() on the hardware
	 * view desynchronises the two the moment a disable() reports failure:
	 * the count stays up, every later enable() is skipped as redundant,
	 * and VBUS never comes back.
	 */
	if (source) {
		if (!chip->vbus_enabled) {
			ret = regulator_enable(chip->vbus_reg);
			if (ret < 0)
				return ret;
			WRITE_ONCE(chip->vbus_enabled, true);
		}

		/*
		 * The "vbus" regulator is an external boost whose source switch
		 * the TCPC does not drive, so POWER_STATUS never reports
		 * SOURCING_VBUS and tcpm would otherwise time out the source
		 * attach. Tell it explicitly, from a work item: tcpm calls
		 * set_vbus() with its port lock held and tcpm_sourcing_vbus()
		 * retakes it, and the rail has to be waited for besides.
		 */
		schedule_work(&chip->sourcing_vbus_work);
	} else if (chip->vbus_enabled) {
		WRITE_ONCE(chip->vbus_enabled, false);
		ret = regulator_disable(chip->vbus_reg);
		if (ret < 0)
			return ret;
	}

	return 1;
}

static void process_power_status(struct max_tcpci_chip *chip)
{
	u8 pwr_status;
	int ret;

	ret = max_tcpci_read8(chip, TCPC_POWER_STATUS, &pwr_status);
	if (ret < 0)
		return;

	if (pwr_status == 0xff)
		max_tcpci_init_regs(chip);
	else if (pwr_status & TCPC_POWER_STATUS_SOURCING_VBUS)
		tcpm_sourcing_vbus(chip->port);
	else
		tcpm_vbus_change(chip->port);
}

static void max_tcpci_frs_sourcing_vbus(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	/*
	 * For Fast Role Swap case, Boost turns on autonomously without
	 * AP intervention, but, needs AP to enable source mode explicitly
	 * for AP to regain control.
	 */
	max_tcpci_set_vbus(tcpci, tdata, true, false);
}

static void process_tx(struct max_tcpci_chip *chip, u16 status)
{
	if (status & TCPC_ALERT_TX_SUCCESS)
		tcpm_pd_transmit_complete(chip->port, TCPC_TX_SUCCESS);
	else if (status & TCPC_ALERT_TX_DISCARDED)
		tcpm_pd_transmit_complete(chip->port, TCPC_TX_DISCARDED);
	else if (status & TCPC_ALERT_TX_FAILED)
		tcpm_pd_transmit_complete(chip->port, TCPC_TX_FAILED);

	/* Reinit regs as Hard reset sets them to default value */
	if ((status & TCPC_ALERT_TX_SUCCESS) && (status & TCPC_ALERT_TX_FAILED))
		max_tcpci_init_regs(chip);
}

/* Enable USB switches when partner is USB communications capable */
static void max_tcpci_set_partner_usb_comm_capable(struct tcpci *tcpci, struct tcpci_data *data,
						   bool capable)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(data);
	int ret;

	ret = max_tcpci_write8(chip, TCPC_VENDOR_USBSW_CTRL, capable ?
			       TCPC_VENDOR_USBSW_CTRL_ENABLE_USB_DATA :
			       TCPC_VENDOR_USBSW_CTRL_DISABLE_USB_DATA);

	if (ret < 0)
		dev_err(chip->dev, "Failed to enable USB switches");
}

/*
 * The same USB switches as a connector state, for ports that never learn the
 * partner's USB_COMM bit.  That bit only arrives with a PD contract, so on a
 * pd-disable port the switches would be turned off at port reset and never
 * turned back on.  TCPM drives TYPEC_STATE_USB from tcpm_set_roles() on every
 * attach and TYPEC_STATE_SAFE from tcpm_reset_port() on every detach,
 * independently of PD, which is the signal a non-PD port does get.
 */
static u8 max_tcpci_sbusw_val(struct max_tcpci_chip *chip, bool dp)
{
	u8 ctrl = 0;

	if (!dp)
		return SBUSW_OFF;
	if (chip->product_id != MAX77779_PRODUCT_ID)
		return SBUSW_PATH_1;

	/* tcpm has already written the plug orientation into TCPC_CTRL */
	max_tcpci_read8(chip, TCPC_TCPC_CTRL, &ctrl);
	return ctrl & TCPC_TCPC_CTRL_ORIENTATION ? SBUSW_XBAR_POL_REVERSE :
						   SBUSW_XBAR_POL_NORMAL;
}

/*
 * Route the connector's SBU pair to the SoC's DP AUX lines, and raise the
 * pull-up rail to the 3.3V AUX wants while they are routed. The max77759 path
 * is already corrected for the plug orientation; the max77779 crossbar takes
 * the polarity explicitly, see max_tcpci_sbusw_val().
 *
 * Without this AUX never reaches the sink, and a DP partner that is otherwise
 * fully negotiated -- mode entered, lanes muxed, HPD asserted -- can never be
 * link trained.
 */
static int max_tcpci_sbu_switch(struct max_tcpci_chip *chip, bool dp)
{
	int ret;

	/*
	 * The pair belongs to the debug UART, so there is nothing to route here:
	 * leave both the switch and the AUX pull-up exactly as they are.
	 */
	if (max_tcpci_conf_sbu)
		return 0;

	if (chip->sbu_reg && dp != chip->sbu_reg_enabled) {
		if (dp) {
			regulator_set_voltage(chip->sbu_reg, SBU_PULLUP_UV,
					      SBU_PULLUP_UV);
			ret = regulator_enable(chip->sbu_reg);
		} else {
			ret = regulator_disable(chip->sbu_reg);
		}

		if (ret < 0)
			dev_err(chip->dev, "Failed to %s the SBU pull-up: %d\n",
				dp ? "enable" : "disable", ret);
		else
			chip->sbu_reg_enabled = dp;
	}

	ret = max_tcpci_write8(chip, TCPC_VENDOR_SBUSW_CTRL,
			       max_tcpci_sbusw_val(chip, dp));
	if (ret < 0)
		dev_err(chip->dev, "Failed to %s the SBU switch: %d\n",
			dp ? "close" : "open", ret);

	return ret;
}

/* Route the SBU pair to the debug UART.  Only called when conf_sbu is set. */
static int max_tcpci_sbu_uart(struct max_tcpci_chip *chip)
{
	return max_tcpci_write8(chip, TCPC_VENDOR_SBUSW_CTRL,
				SBUSW_SERIAL_UART);
}

static int max_tcpci_mux_set(struct typec_mux_dev *mux,
			     struct typec_mux_state *state)
{
	struct max_tcpci_chip *chip = typec_mux_get_drvdata(mux);
	int ret;

	switch (state->mode) {
	case TYPEC_DP_STATE_A:
	case TYPEC_DP_STATE_B:
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_D:
	case TYPEC_DP_STATE_E:
	case TYPEC_DP_STATE_F:
		/*
		 * DP Alt Mode uses the SBU pins for AUX.
		 *
		 * Do not touch the USB2 D+/D- switch here.
		 * The USB communication capability callback controls
		 * that switch for PD connections.
		 *
		 * In particular, entering DP Alt Mode involves a
		 * temporary SAFE mux state. USB2 must remain active
		 * across that transition.
		 */
		return max_tcpci_sbu_switch(chip, true);

	case TYPEC_STATE_SAFE:
		/*
		 * SAFE is also used during Alt Mode transitions.
		 *
		 * Do not disconnect USB2 here. On a genuine detach,
		 * tcpm_reset_port() calls
		 * set_partner_usb_comm_capable(false), which disables
		 * the USB2 switch separately.
		 */
		return max_tcpci_sbu_switch(chip, false);

	case TYPEC_STATE_USB:
		/*
		 * Enable USB2 for ordinary USB connections, including
		 * non-PD partners that never report USB_COMM.
		 */
		max_tcpci_sbu_switch(chip, false);

		ret = max_tcpci_write8(chip, TCPC_VENDOR_USBSW_CTRL,
				       TCPC_VENDOR_USBSW_CTRL_ENABLE_USB_DATA);
		if (ret < 0)
			dev_err(chip->dev, "Failed to enable USB2 switch: %d\n",
				ret);

		return ret;

	default:
		/* Other alternate and accessory modes are unchanged. */
		return 0;
	}
}

static irqreturn_t _max_tcpci_irq(struct max_tcpci_chip *chip, u16 status)
{
	u16 mask;
	int ret;
	u8 reg_status;

	/*
	 * Clear alert status for everything except RX_STATUS, which shouldn't
	 * be cleared until we have successfully retrieved message.
	 */
	if (status & ~TCPC_ALERT_RX_STATUS) {
		mask = status & ~(TCPC_ALERT_RX_STATUS
				  | (status & TCPC_ALERT_RX_BUF_OVF));
		ret = max_tcpci_write16(chip, TCPC_ALERT, mask);
		if (ret < 0) {
			dev_err(chip->dev, "ALERT clear failed\n");
			return ret;
		}
	}

	if (status & TCPC_ALERT_RX_BUF_OVF && !(status & TCPC_ALERT_RX_STATUS)) {
		ret = max_tcpci_write16(chip, TCPC_ALERT, (TCPC_ALERT_RX_STATUS |
							  TCPC_ALERT_RX_BUF_OVF));
		if (ret < 0) {
			dev_err(chip->dev, "ALERT clear failed\n");
			return ret;
		}
	}

	if (status & TCPC_ALERT_FAULT) {
		ret = max_tcpci_read8(chip, TCPC_FAULT_STATUS, &reg_status);
		if (ret < 0)
			return ret;

		ret = max_tcpci_write8(chip, TCPC_FAULT_STATUS, reg_status);
		if (ret < 0)
			return ret;

		if (reg_status & TCPC_FAULT_STATUS_VCONN_OC) {
			chip->veto_vconn_swap = true;
			tcpm_port_error_recovery(chip->port);
		}
	}

	if (status & TCPC_ALERT_EXTND) {
		ret = max_tcpci_read8(chip, TCPC_ALERT_EXTENDED, &reg_status);
		if (ret < 0)
			return ret;

		ret = max_tcpci_write8(chip, TCPC_ALERT_EXTENDED, reg_status);
		if (ret < 0)
			return ret;

		if (reg_status & TCPC_SINK_FAST_ROLE_SWAP) {
			dev_info(chip->dev, "FRS Signal\n");
			tcpm_sink_frs(chip->port);
		}
	}

	if (status & TCPC_ALERT_EXTENDED_STATUS) {
		ret = max_tcpci_read8(chip, TCPC_EXTENDED_STATUS, (u8 *)&reg_status);
		if (ret >= 0 && (reg_status & TCPC_EXTENDED_STATUS_VSAFE0V))
			tcpm_vbus_change(chip->port);
	}

	if (status & TCPC_ALERT_RX_STATUS)
		process_rx(chip, status);

	if (status & TCPC_ALERT_VBUS_DISCNCT)
		tcpm_vbus_change(chip->port);

	if (status & TCPC_ALERT_CC_STATUS) {
		bool cc_handled = false;

		if (max_tcpci_contaminant &&
		    (chip->contaminant_state == DETECTED || tcpm_port_is_toggling(chip->port))) {
			if (!max_contaminant_is_contaminant(chip, false, &cc_handled))
				tcpm_port_clean(chip->port);
		}
		if (!cc_handled)
			tcpm_cc_change(chip->port);
	}

	if (status & TCPC_ALERT_POWER_STATUS)
		process_power_status(chip);

	if (status & TCPC_ALERT_RX_HARD_RST) {
		tcpm_pd_hard_reset(chip->port);
		max_tcpci_init_regs(chip);
	}

	if (status & TCPC_ALERT_TX_SUCCESS || status & TCPC_ALERT_TX_DISCARDED || status &
	    TCPC_ALERT_TX_FAILED)
		process_tx(chip, status);

	return IRQ_HANDLED;
}

static irqreturn_t max_tcpci_irq(int irq, void *dev_id)
{
	struct max_tcpci_chip *chip = dev_id;
	u16 status;
	irqreturn_t irq_return = IRQ_HANDLED;
	int ret;

	pm_wakeup_event(chip->dev, PD_ACTIVITY_TIMEOUT_MS);

	if (!chip->port)
		return IRQ_HANDLED;

	ret = max_tcpci_read16(chip, TCPC_ALERT, &status);
	if (ret < 0) {
		dev_err(chip->dev, "ALERT read failed\n");
		return ret;
	}
	while (status) {
		irq_return = _max_tcpci_irq(chip, status);
		/* Do not return if a (new) ALERT is set (again). */
		ret = max_tcpci_read16(chip, TCPC_ALERT, &status);
		if (ret < 0)
			break;
	}

	return irq_return;
}

static int max_tcpci_start_toggling(struct tcpci *tcpci, struct tcpci_data *tdata,
				    enum typec_cc_status cc)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(tdata);

	max_tcpci_init_regs(chip);

	return 0;
}

static int tcpci_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	/*
	 * Generic TCPCI overwrites the regs once this driver initializes
	 * them. Prevent this by returning -1.
	 */
	return -1;
}

static void max_tcpci_check_contaminant(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(tdata);
	bool cc_handled;

	if (!max_contaminant_is_contaminant(chip, true, &cc_handled))
		tcpm_port_clean(chip->port);
}

static bool max_tcpci_attempt_vconn_swap_discovery(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(tdata);

	if (chip->veto_vconn_swap) {
		chip->veto_vconn_swap = false;
		return false;
	}

	return true;
}

static int max_tcpci_get_current_limit(struct tcpci *tcpci,
				       struct tcpci_data *tdata)
{
	struct max_tcpci_chip *chip = tdata_to_max_tcpci(tdata);
	u8 status;
	int ret;

	/* Returns 0 if BC1.2 detection is disabled or has not finished yet. */
	ret = max_tcpci_read8(chip, TCPC_VENDOR_BC_STATUS1, &status);
	if (ret < 0)
		return 0;

	switch (FIELD_GET(CHGTYP, status)) {
	case CHGTYP_SDP:
		/*
		 * Assume a configured USB 2.0 device until the USB stack can
		 * report enumerated SDP limits to TCPM.
		 */
		return 500;
	case CHGTYP_CDP:
	case CHGTYP_DCP:
		return 1500;
	default:
		return 0;
	}
}

static void max_tcpci_unregister_tcpci_port(void *tcpci)
{
	tcpci_unregister_port(tcpci);
}

static int max_tcpci_ext_bst_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	return GPIO_LINE_DIRECTION_OUT;
}

static int max_tcpci_ext_bst_get(struct gpio_chip *gc, unsigned int offset)
{
	struct max_tcpci_chip *chip = gpiochip_get_data(gc);
	u8 val;
	int ret;

	ret = max_tcpci_read8(chip, TCPC_VENDOR_EXTBST_CTRL, &val);
	if (ret)
		return ret;

	return !!(val & EXT_BST_EN);
}

static int max_tcpci_ext_bst_set(struct gpio_chip *gc, unsigned int offset,
				 int value)
{
	struct max_tcpci_chip *chip = gpiochip_get_data(gc);

	return max_tcpci_write8(chip, TCPC_VENDOR_EXTBST_CTRL,
				value ? EXT_BST_EN : 0);
}

static int max_tcpci_ext_bst_direction_output(struct gpio_chip *gc,
					      unsigned int offset, int value)
{
	return max_tcpci_ext_bst_set(gc, offset, value);
}

/*
 * The MAX77759 TCPC exposes a single GPIO (EXT_BST_EN) that enables an external
 * VBUS boost. On boards that source OTG VBUS this way (e.g. gs401/komodo), it
 * is consumed by the charger's OTG regulator. Register it so that consumer can
 * drive it; harmless on boards that don't reference it.
 */
static int max_tcpci_gpio_init(struct max_tcpci_chip *chip)
{
	if (!IS_ENABLED(CONFIG_GPIOLIB))
		return 0;

	chip->gpio.label = "max77759_tcpc_gpio";
	chip->gpio.parent = chip->dev;
	chip->gpio.owner = THIS_MODULE;
	chip->gpio.base = -1;
	chip->gpio.ngpio = 1;
	chip->gpio.can_sleep = true;
	chip->gpio.get_direction = max_tcpci_ext_bst_get_direction;
	chip->gpio.direction_output = max_tcpci_ext_bst_direction_output;
	chip->gpio.get = max_tcpci_ext_bst_get;
	chip->gpio.set = max_tcpci_ext_bst_set;

	return devm_gpiochip_add_data(chip->dev, &chip->gpio, chip);
}

static void max_tcpci_unregister_mux(void *mux)
{
	typec_mux_unregister(mux);
}

static int max_tcpci_register_mux(struct max_tcpci_chip *chip)
{
	struct typec_mux_desc mux_desc;

	/*
	 * Only boards that link the connector back to this device expect the
	 * switches to follow the connector state; leave the rest on the
	 * USB_COMM path alone.  Register before the port, or its mode-switch
	 * lookup defers on a mux this same probe has not created yet.
	 */
	if (!device_property_present(chip->dev, "mode-switch"))
		return 0;

	mux_desc = (struct typec_mux_desc){
		.fwnode = dev_fwnode(chip->dev),
		.set = max_tcpci_mux_set,
		.drvdata = chip,
		.name = dev_name(chip->dev),
	};

	chip->mux = typec_mux_register(chip->dev, &mux_desc);
	if (IS_ERR(chip->mux))
		return dev_err_probe(chip->dev, PTR_ERR(chip->mux),
				     "USB switch mode-switch registration failed\n");

	return devm_add_action_or_reset(chip->dev, max_tcpci_unregister_mux,
					chip->mux);
}

static int max_tcpci_probe(struct i2c_client *client)
{
	int ret;
	struct max_tcpci_chip *chip;
	u8 power_status;

	chip = devm_kzalloc_obj(&client->dev, *chip);
	if (!chip)
		return -ENOMEM;

	chip->client = client;
	chip->data.regmap = devm_regmap_init_i2c(client, &max_tcpci_regmap_config);
	if (IS_ERR(chip->data.regmap))
		return dev_err_probe(&client->dev, PTR_ERR(chip->data.regmap),
				     "Regmap init failed\n");

	chip->dev = &client->dev;
	i2c_set_clientdata(client, chip);

	ret = max_tcpci_read8(chip, TCPC_POWER_STATUS, &power_status);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "Failed to read TCPC_POWER_STATUS\n");

	/* Chip level tcpci callbacks */
	chip->data.set_vbus = max_tcpci_set_vbus;
	chip->data.start_drp_toggling = max_tcpci_start_toggling;
	chip->data.TX_BUF_BYTE_x_hidden = true;
	chip->data.init = tcpci_init;
	chip->data.frs_sourcing_vbus = max_tcpci_frs_sourcing_vbus;
	chip->data.auto_discharge_disconnect = true;
	chip->data.vbus_vsafe0v = true;
	chip->data.set_partner_usb_comm_capable = max_tcpci_set_partner_usb_comm_capable;
	if (max_tcpci_contaminant)
		chip->data.check_contaminant = max_tcpci_check_contaminant;
	chip->data.cable_comm_capable = true;
	chip->data.attempt_vconn_swap_discovery = max_tcpci_attempt_vconn_swap_discovery;
	chip->data.get_current_limit = max_tcpci_get_current_limit;

	INIT_WORK(&chip->sourcing_vbus_work, max_tcpci_sourcing_vbus_work);

	max_tcpci_init_regs(chip);

	ret = max_tcpci_register_mux(chip);
	if (ret)
		return ret;

	/*
	 * Optional: boards that route SBU to DP AUX may gate the pair behind a
	 * pull-up rail. Without one the switch still closes, which is all a
	 * board with an always-on rail needs.
	 *
	 * A pullup-supply naming a regulator its provider never registers
	 * defers this port forever, taking PD and charging with it -- describe
	 * the rail only once the PMIC driver actually has a descriptor for it.
	 */
	ret = regmap_raw_read(chip->data.regmap, TCPC_PRODUCT_ID,
			      &chip->product_id, sizeof(chip->product_id));
	if (ret < 0)
		return ret;
	chip->product_id = le16_to_cpu((__force __le16)chip->product_id);

	chip->sbu_reg = devm_regulator_get_optional(chip->dev, "pullup");
	if (IS_ERR(chip->sbu_reg)) {
		if (PTR_ERR(chip->sbu_reg) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		chip->sbu_reg = NULL;
	}

	/*
	 * Put the pair on the UART, rather than trusting whatever the bootloader
	 * left: the switch survives a detach, but not a reprobe or a suspend.
	 */
	if (max_tcpci_conf_sbu) {
		ret = max_tcpci_sbu_uart(chip);
		if (ret < 0)
			return dev_err_probe(&client->dev, ret,
					     "Failed to route SBU to the debug UART\n");

		dev_info(&client->dev,
			 "SBU pinned to the debug UART, DP AUX disabled\n");
	}

	chip->tcpci = tcpci_register_port(chip->dev, &chip->data);
	if (IS_ERR(chip->tcpci))
		return dev_err_probe(&client->dev, PTR_ERR(chip->tcpci),
				     "TCPCI port registration failed\n");

        ret = devm_add_action_or_reset(&client->dev,
				       max_tcpci_unregister_tcpci_port,
				       chip->tcpci);
        if (ret)
                return ret;

	ret = devm_add_action_or_reset(&client->dev,
				       max_tcpci_cancel_sourcing_vbus_work,
				       &chip->sourcing_vbus_work);
	if (ret)
		return ret;

	chip->port = tcpci_get_tcpm_port(chip->tcpci);

	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL, max_tcpci_irq,
					(IRQF_TRIGGER_LOW | IRQF_ONESHOT), dev_name(chip->dev),
					chip);
	if (ret < 0)
		return ret;

	ret = devm_device_init_wakeup(chip->dev);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to init wakeup\n");

	ret = max_tcpci_gpio_init(chip);
	if (ret)
		return dev_err_probe(chip->dev, ret, "Failed to init GPIO\n");

	return 0;
}

static int max_tcpci_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	int ret = 0;

	if (client->irq && device_may_wakeup(dev))
		ret = disable_irq_wake(client->irq);

	/*
	 * The SBU switch does not survive suspend, and with the pair carrying a
	 * console the first thing lost is the log that would say so.  Put it
	 * back before anything else gets a chance to want it.
	 */
	if (max_tcpci_conf_sbu) {
		int sbu_ret = max_tcpci_sbu_uart(i2c_get_clientdata(client));

		if (sbu_ret < 0) {
			dev_err(dev, "Failed to restore SBU to the debug UART: %d\n",
				sbu_ret);
			if (!ret)
				ret = sbu_ret;
		}
	}

	return ret;
}

static int max_tcpci_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	int ret = 0;

	if (client->irq && device_may_wakeup(dev))
		ret = enable_irq_wake(client->irq);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max_tcpci_pm_ops, max_tcpci_suspend,
				max_tcpci_resume);

static const struct i2c_device_id max_tcpci_id[] = {
	{ .name = "maxtcpc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max_tcpci_id);

static const struct of_device_id max_tcpci_of_match[] = {
	{ .compatible = "maxim,max33359", },
	{},
};
MODULE_DEVICE_TABLE(of, max_tcpci_of_match);

static struct i2c_driver max_tcpci_i2c_driver = {
	.driver = {
		.name = "maxtcpc",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = max_tcpci_of_match,
		.pm = pm_sleep_ptr(&max_tcpci_pm_ops),
	},
	.probe = max_tcpci_probe,
	.id_table = max_tcpci_id,
};
module_i2c_driver(max_tcpci_i2c_driver);

MODULE_AUTHOR("Badhri Jagan Sridharan <badhri@google.com>");
MODULE_DESCRIPTION("Maxim TCPCI based USB Type-C Port Controller Interface Driver");
MODULE_LICENSE("GPL v2");
