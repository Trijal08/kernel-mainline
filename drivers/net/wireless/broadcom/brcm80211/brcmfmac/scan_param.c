// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#include <linux/slab.h>
#include <net/cfg80211.h>

#include "core.h"
#include "debug.h"
#include "fwil_types.h"
#include "cfg80211.h"
#include "scan_param.h"

/* Time in ms spent on the home channel between two scanned channels */
#define BRCMF_SCAN_HOME_TIME_MS		45

/* Firmware that sets itself up doesn't return to the home channel on its own
 * during a scan, which stops all traffic until the scan is over. It must not be
 * asked to while there is no home channel though, as the scan then never ends.
 */
static __le32 brcmf_scan_home_time(struct brcmf_cfg80211_info *cfg)
{
	struct brcmf_if *ifp = brcmf_get_ifp(cfg->pub, 0);

	if (cfg->pub->fw_preinit && ifp && ifp->vif &&
	    test_bit(BRCMF_VIF_STATUS_CONNECTED, &ifp->vif->sme_state))
		return cpu_to_le32(BRCMF_SCAN_HOME_TIME_MS);

	return cpu_to_le32(-1);
}

static u32 brcmf_scan_type(struct brcmf_cfg80211_info *cfg,
			   struct cfg80211_scan_request *request)
{
	bool passive = !request->n_ssids ||
		       request == cfg->escan_info.passive_request;
	u32 type;
	u32 i;

	/* There is one type for the whole scan, so a single channel that must
	 * not be probed makes all of it passive.
	 */
	for (i = 0; i < request->n_channels && !passive; i++)
		passive = request->channels[i]->flags & IEEE80211_CHAN_NO_IR;

	type = passive ? BRCMF_SCANTYPE_PASSIVE : BRCMF_SCANTYPE_ACTIVE;
	if (request->flags & NL80211_SCAN_FLAG_LOW_SPAN)
		type |= BRCMF_SCANFLAGS_LOW_SPAN;
	if (request->flags & NL80211_SCAN_FLAG_HIGH_ACCURACY)
		type |= BRCMF_SCANFLAGS_HIGH_ACCURACY;
	if (request->flags & NL80211_SCAN_FLAG_LOW_POWER)
		type |= BRCMF_SCANFLAGS_LOW_POWER;
	if (request->flags & NL80211_SCAN_FLAG_LOW_PRIORITY)
		type |= BRCMF_SCANFLAGS_LOW_PRIO;

	return type;
}

static void brcmf_scan_fill_lists(struct brcmf_cfg80211_info *cfg,
				  struct cfg80211_scan_request *request,
				  __le16 *channel_list,
				  struct brcmf_ssid_le *ssid_le)
{
	u16 chanspec;
	int i;

	brcmf_dbg(SCAN, "scanning %u channels for %d SSIDs\n",
		  request->n_channels, request->n_ssids);

	for (i = 0; i < request->n_channels; i++) {
		chanspec = channel_to_chanspec(&cfg->d11inf,
					       request->channels[i]);
		brcmf_dbg(SCAN, "Chan : %d, Channel spec: %x\n",
			  request->channels[i]->hw_value, chanspec);
		channel_list[i] = cpu_to_le16(chanspec);
	}

	for (i = 0; i < request->n_ssids; i++) {
		struct cfg80211_ssid *ssid = &request->ssids[i];

		brcmf_dbg(SCAN, "%d: scan for %.*s size=%d\n", i,
			  ssid->ssid_len, ssid->ssid, ssid->ssid_len);
		ssid_le[i].SSID_len = cpu_to_le32(ssid->ssid_len);
		memcpy(ssid_le[i].SSID, ssid->ssid, ssid->ssid_len);
	}
}

void *brcmf_scan_params_alloc(struct brcmf_cfg80211_info *cfg,
			      struct cfg80211_scan_request *request,
			      size_t headroom, size_t *size)
{
	u32 type = BRCMF_SCANTYPE_ACTIVE;
	u16 version = cfg->pub->scan_ver;
	__le32 unset = cpu_to_le32(-1);
	size_t channels_len;
	__le16 *channel_list;
	__le32 channel_num;
	u8 ssid_type = 0;
	size_t length;
	void *buf;

	switch (version) {
	case BRCMF_SCAN_PARAMS_VERSION_V1:
		length = offsetof(struct brcmf_scan_params_le,
				  channel_list);
		break;
	case BRCMF_SCAN_PARAMS_VERSION_V2:
	case BRCMF_SCAN_PARAMS_VERSION_V3:
		length = offsetof(struct brcmf_scan_params_v2_le,
				  channel_list);
		break;
	case BRCMF_SCAN_PARAMS_VERSION_V4:
		length = offsetof(struct brcmf_scan_params_v4_le,
				  channel_list);
		break;
	default:
		return NULL;
	}

	if (request) {
		channels_len = ALIGN(request->n_channels * sizeof(__le16),
				     sizeof(__le32));
		buf = kzalloc(headroom + length + channels_len +
			      request->n_ssids * sizeof(struct brcmf_ssid_le),
			      GFP_KERNEL);
	} else {
		channels_len = sizeof(__le16);
		buf = kzalloc(headroom + length + channels_len, GFP_KERNEL);
	}
	if (!buf)
		return NULL;

	channel_list = buf + headroom + length;
	length += channels_len;

	if (request) {
		brcmf_scan_fill_lists(cfg, request, channel_list,
				      (void *)channel_list + channels_len);
		length += request->n_ssids * sizeof(struct brcmf_ssid_le);
		type = brcmf_scan_type(cfg, request);
		if (request->flags & NL80211_SCAN_FLAG_COLOCATED_6GHZ)
			ssid_type = BRCMF_SCANSSID_INC_RNR;
		channel_num = cpu_to_le32(request->n_channels |
					  request->n_ssids <<
					  BRCMF_SCAN_PARAMS_NSSID_SHIFT);
	} else {
		channel_list[0] = cpu_to_le16(-1);
		channel_num = cpu_to_le32(1);
	}

	if (version == BRCMF_SCAN_PARAMS_VERSION_V1) {
		struct brcmf_scan_params_le *params = buf + headroom;

		eth_broadcast_addr(params->bssid);
		params->bss_type = DOT11_BSSTYPE_ANY;
		params->scan_type = type;
		params->nprobes = unset;
		params->active_time = unset;
		params->passive_time = unset;
		params->home_time = brcmf_scan_home_time(cfg);
		params->channel_num = channel_num;
	} else if (version == BRCMF_SCAN_PARAMS_VERSION_V4) {
		struct brcmf_scan_params_v4_le *params = buf + headroom;

		params->version = cpu_to_le16(version);
		params->length = cpu_to_le16(length);
		eth_broadcast_addr(params->bssid);
		params->bss_type = DOT11_BSSTYPE_ANY;
		params->ssid_type = ssid_type;
		params->scan_type = cpu_to_le32(type);
		params->nprobes = unset;
		params->active_time = unset;
		params->passive_time = unset;
		params->home_time = brcmf_scan_home_time(cfg);
		params->channel_num = channel_num;
	} else {
		struct brcmf_scan_params_v2_le *params = buf + headroom;

		params->version = cpu_to_le16(version);
		params->length = cpu_to_le16(length);
		eth_broadcast_addr(params->bssid);
		params->bss_type = DOT11_BSSTYPE_ANY;
		if (version == BRCMF_SCAN_PARAMS_VERSION_V3)
			params->ssid_type = ssid_type;
		params->scan_type = cpu_to_le32(type);
		params->nprobes = unset;
		params->active_time = unset;
		params->passive_time = unset;
		params->home_time = brcmf_scan_home_time(cfg);
		params->channel_num = channel_num;
	}

	*size = headroom + length;
	return buf;
}

int brcmf_scan_params_set_version(struct brcmf_pub *drvr, u16 version)
{
	if (version < BRCMF_SCAN_PARAMS_VERSION_V1 ||
	    version > BRCMF_SCAN_PARAMS_VERSION_V4)
		return -EOPNOTSUPP;

	drvr->scan_ver = version;
	return 0;
}
