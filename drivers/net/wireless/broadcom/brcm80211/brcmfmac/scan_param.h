/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#ifndef BRCMFMAC_SCAN_PARAM_H
#define BRCMFMAC_SCAN_PARAM_H

struct brcmf_cfg80211_info;
struct brcmf_pub;
struct cfg80211_scan_request;

/**
 * brcmf_scan_params_set_version() - select the scan parameters to use.
 *
 * @drvr: driver instance.
 * @version: version of the scan parameters the firmware takes.
 *
 * Return: 0 if the driver knows that version, error code otherwise.
 */
int brcmf_scan_params_set_version(struct brcmf_pub *drvr, u16 version);

/**
 * brcmf_scan_params_alloc() - build the scan parameters for a request.
 *
 * @cfg: cfg80211 private data.
 * @request: scan to describe, or NULL to abort the running one.
 * @headroom: bytes to leave free in front of the parameters.
 * @size: size of the returned buffer, with the headroom.
 *
 * Return: the buffer, which the caller has to free, or NULL.
 */
void *brcmf_scan_params_alloc(struct brcmf_cfg80211_info *cfg,
			      struct cfg80211_scan_request *request,
			      size_t headroom, size_t *size);

#endif /* BRCMFMAC_SCAN_PARAM_H */
