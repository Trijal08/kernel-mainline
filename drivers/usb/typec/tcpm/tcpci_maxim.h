/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright 2022 Google, Inc
 *
 * MAXIM TCPC header file.
 */
#ifndef TCPCI_MAXIM_H_
#define TCPCI_MAXIM_H_

#include <linux/gpio/driver.h>
#include <linux/workqueue.h>

#define VENDOR_CC_STATUS2                       0x85
#define CC1_VUFP_RD0P5                          BIT(1)
#define CC2_VUFP_RD0P5                          BIT(5)

#define TCPC_VENDOR_BC_STATUS1                  0x87
#define CHGTYP                                  GENMASK(1, 0)
#define CHGTYP_NOT_ATTACHED                     0
#define CHGTYP_SDP                              1
#define CHGTYP_CDP                              2
#define CHGTYP_DCP                              3

#define TCPC_VENDOR_FLADC_STATUS                0x89

#define TCPC_VENDOR_CC_CTRL1                    0x8c
#define CCCONNDRY                               BIT(7)
#define CCCOMPEN                                BIT(5)

#define TCPC_VENDOR_CC_CTRL2                    0x8d
#define SBUOVPDIS                               BIT(7)
#define CCOVPDIS                                BIT(6)
#define SBURPCTRL                               BIT(5)
#define CCLPMODESEL                             GENMASK(4, 3)
#define LOW_POWER_MODE_DISABLE                  0
#define ULTRA_LOW_POWER_MODE                    1
#define CCRPCTRL                                GENMASK(2, 0)
#define UA_1_SRC                                1
#define UA_80_SRC                               3

#define TCPC_VENDOR_CC_CTRL3                    0x8e
#define CCWTRDEB                                GENMASK(7, 6)
#define CCWTRDEB_1MS                            1
#define CCWTRSEL                                GENMASK(5, 3)
#define CCWTRSEL_1V                             0x4
#define CCLADDERDIS                             BIT(2)
#define WTRCYCLE                                GENMASK(0, 0)
#define WTRCYCLE_2_4_S                          0
#define WTRCYCLE_4_8_S                          1

#define TCPC_VENDOR_ADC_CTRL1                   0x91
#define ADCINSEL                                GENMASK(7, 5)
#define ADCEN                                   BIT(0)

/* External VBUS boost enable, exposed as a single GPIO (e.g. komodo). */
#define TCPC_VENDOR_EXTBST_CTRL                 0x92
#define EXT_BST_EN                              BIT(0)

/*
 * SBU crossbar switch: routes the connector's SBU1/SBU2 to the SoC's DP AUX
 * pair. max77759 has a single orientation-corrected path; the max77779
 * crossbar takes an explicit polarity instead.
 */
#define TCPC_VENDOR_SBUSW_CTRL                  0x94
#define SBUSW_OFF                               0x0
#define SBUSW_PATH_1                            0x9
/* max77779 crossbar: bit 7 closes it, bit 6 swaps SBU1/SBU2 for a flipped plug */
#define SBUSW_XBAR_POL_NORMAL                   BIT(7)
#define SBUSW_XBAR_POL_REVERSE                  (BIT(7) | BIT(6))
#define MAX77779_PRODUCT_ID                     0x7779
/* Routes the SBU pair to the SoC's debug UART instead of to DP AUX. */
#define SBUSW_SERIAL_UART                       0x12

/* What DP AUX wants on the SBU pull-up rail while the switch is closed. */
#define SBU_PULLUP_UV                           3300000

/*
 * Set from the command line to keep the connector's SBU pair on the debug
 * UART.  Nothing in the driver may move the SBU switch while this is set.
 */
extern bool max_tcpci_conf_sbu;

enum contamiant_state {
	NOT_DETECTED,
	DETECTED,
	SINK,
};

/*
 * @potential_contaminant:
 *		Last returned result to tcpm indicating whether the TCPM port
 *		has potential contaminant.
 */
struct max_tcpci_chip {
	struct tcpci_data data;
	struct tcpci *tcpci;
	struct device *dev;
	struct i2c_client *client;
	struct tcpm_port *port;
	enum contamiant_state contaminant_state;
	bool veto_vconn_swap;
	struct regulator *vbus_reg;
	/* Our own enable state for vbus_reg; see max_tcpci_set_vbus(). */
	bool vbus_enabled;
	u16 product_id;
	/* SBU/AUX pull-up rail, raised to 3.3V while DP alt mode is up */
	struct regulator *sbu_reg;
	bool sbu_reg_enabled;
	struct typec_mux_dev *mux;
	struct gpio_chip gpio;
	struct work_struct sourcing_vbus_work;
};

static inline int max_tcpci_read16(struct max_tcpci_chip *chip, unsigned int reg, u16 *val)
{
	return regmap_raw_read(chip->data.regmap, reg, val, sizeof(u16));
}

static inline int max_tcpci_write16(struct max_tcpci_chip *chip, unsigned int reg, u16 val)
{
	return regmap_raw_write(chip->data.regmap, reg, &val, sizeof(u16));
}

static inline int max_tcpci_read8(struct max_tcpci_chip *chip, unsigned int reg, u8 *val)
{
	return regmap_raw_read(chip->data.regmap, reg, val, sizeof(u8));
}

static inline int max_tcpci_write8(struct max_tcpci_chip *chip, unsigned int reg, u8 val)
{
	return regmap_raw_write(chip->data.regmap, reg, &val, sizeof(u8));
}

/**
 * max_contaminant_is_contaminant - Test if CC was toggled due to contaminant
 *
 * @chip: Handle to a struct max_tcpci_chip
 * @disconnect_while_debounce: Whether the disconnect was detected when CC
 *      		       pins were debouncing
 * @cc_handled: Returns whether or not update to CC status was handled here
 *
 * Determine if a contaminant was detected.
 *
 * Returns: true if a contaminant was detected, false otherwise. cc_handled
 * is updated to reflect whether or not further CC handling is required.
 */
bool max_contaminant_is_contaminant(struct max_tcpci_chip *chip, bool disconnect_while_debounce,
				    bool *cc_handled);

#endif  // TCPCI_MAXIM_H_
