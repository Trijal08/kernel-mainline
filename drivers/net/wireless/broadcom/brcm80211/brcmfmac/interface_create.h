/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#ifndef BRCMFMAC_INTERFACE_CREATE_H
#define BRCMFMAC_INTERFACE_CREATE_H

struct brcmf_if;

/**
 * brcmf_cfg80211_request_sta_if() - have the firmware create a station interface.
 *
 * @ifp: primary interface.
 * @macaddr: address of the new interface, all zeroes to derive one.
 *
 * Return: 0 in case of success, error code otherwise.
 */
int brcmf_cfg80211_request_sta_if(struct brcmf_if *ifp, const u8 *macaddr);

/**
 * brcmf_cfg80211_request_ap_if() - have the firmware create an AP interface.
 *
 * @ifp: primary interface.
 *
 * Return: 0 in case of success, error code otherwise.
 */
int brcmf_cfg80211_request_ap_if(struct brcmf_if *ifp);

#endif /* BRCMFMAC_INTERFACE_CREATE_H */
