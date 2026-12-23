/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#ifndef BRCMFMAC_JOIN_PARAM_H
#define BRCMFMAC_JOIN_PARAM_H

struct brcmf_pub;

/**
 * struct brcmf_join_target - the network to join.
 *
 * @ssid: SSID.
 * @ssid_len: length of @ssid.
 * @bssid: BSS to join, or NULL for any.
 * @chanspec: channel to look for the network on.
 * @has_chanspec: @chanspec is valid, otherwise all channels are searched.
 */
struct brcmf_join_target {
	const u8 *ssid;
	size_t ssid_len;
	const u8 *bssid;
	u16 chanspec;
	bool has_chanspec;
};

/**
 * brcmf_join_params_set_version() - select the join parameters to use.
 *
 * @drvr: driver instance.
 * @version: version of the join parameters the firmware takes.
 *
 * Return: 0 if the driver knows that version, error code otherwise.
 */
int brcmf_join_params_set_version(struct brcmf_pub *drvr, u16 version);

/**
 * brcmf_join_params_alloc() - build the parameters of BRCMF_C_SET_SSID.
 *
 * @drvr: driver instance.
 * @target: the network to join.
 * @size: size of the returned buffer.
 *
 * Return: the buffer, which the caller has to free, or NULL.
 */
void *brcmf_join_params_alloc(struct brcmf_pub *drvr,
			      const struct brcmf_join_target *target,
			      size_t *size);

/**
 * brcmf_ext_join_params_alloc() - build the parameters of the "join" iovar.
 *
 * @drvr: driver instance.
 * @target: the network to join.
 * @size: size of the returned buffer.
 *
 * Return: the buffer, which the caller has to free, or NULL.
 */
void *brcmf_ext_join_params_alloc(struct brcmf_pub *drvr,
				  const struct brcmf_join_target *target,
				  size_t *size);

#endif /* BRCMFMAC_JOIN_PARAM_H */
