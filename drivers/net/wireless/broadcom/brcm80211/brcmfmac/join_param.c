// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#include <linux/slab.h>
#include <net/cfg80211.h>

#include "core.h"
#include "fwil_types.h"
#include "join_param.h"

#define BRCMF_SCAN_JOIN_ACTIVE_DWELL_TIME_MS	320
#define BRCMF_SCAN_JOIN_PASSIVE_DWELL_TIME_MS	400
#define BRCMF_SCAN_JOIN_PROBE_INTERVAL_MS	20

static size_t brcmf_assoc_params_size(u16 version, u32 n_chanspecs)
{
	switch (version) {
	case 0:
		return struct_size_t(struct brcmf_assoc_params_le,
				     chanspec_list, n_chanspecs);
	case 1:
		return struct_size_t(struct brcmf_assoc_params_v1_le,
				     chanspec_list, n_chanspecs);
	case 2:
		return struct_size_t(struct brcmf_assoc_params_v2_le,
				     chanspec_list, n_chanspecs);
	default:
		return struct_size_t(struct brcmf_assoc_params_v3_le,
				     chanspec_list, n_chanspecs);
	}
}

static void brcmf_join_fill_ssid(struct brcmf_ssid_le *ssid_le,
				 const struct brcmf_join_target *target)
{
	u32 ssid_len = min_t(u32, target->ssid_len, IEEE80211_MAX_SSID_LEN);

	ssid_le->SSID_len = cpu_to_le32(ssid_len);
	memcpy(ssid_le->SSID, target->ssid, ssid_len);
}

static void brcmf_join_fill_assoc(void *assoc, u16 version,
				  const struct brcmf_join_target *target)
{
	__le32 *chanspec_num;
	__le16 *chanspec_list;
	u8 *bssid;

	if (version == 0) {
		struct brcmf_assoc_params_le *params = assoc;

		bssid = params->bssid;
		chanspec_num = &params->chanspec_num;
		chanspec_list = params->chanspec_list;
	} else if (version == 1) {
		struct brcmf_assoc_params_v1_le *params = assoc;

		params->version = cpu_to_le16(version);
		bssid = params->bssid;
		chanspec_num = &params->chanspec_num;
		chanspec_list = params->chanspec_list;
	} else if (version == 2) {
		struct brcmf_assoc_params_v2_le *params = assoc;

		params->version = cpu_to_le16(version);
		bssid = params->bssid;
		chanspec_num = &params->chanspec_num;
		chanspec_list = params->chanspec_list;
	} else {
		struct brcmf_assoc_params_v3_le *params = assoc;

		params->version = cpu_to_le16(version);
		bssid = params->bssid;
		chanspec_num = &params->chanspec_num;
		chanspec_list = params->chanspec_list;
	}

	if (target->bssid)
		ether_addr_copy(bssid, target->bssid);
	else
		eth_broadcast_addr(bssid);

	if (target->has_chanspec) {
		*chanspec_num = cpu_to_le32(1);
		chanspec_list[0] = cpu_to_le16(target->chanspec);
	}
}

static void brcmf_join_fill_scan(struct brcmf_join_scan_params_le *scan_le,
				 u16 version, bool has_chanspec)
{
	/* -1 stands for the default before the parameters got a version */
	scan_le->scan_type = version ? 0 : -1;
	scan_le->home_time = cpu_to_le32(-1);

	if (!has_chanspec) {
		scan_le->active_time = cpu_to_le32(-1);
		scan_le->passive_time = cpu_to_le32(-1);
		scan_le->nprobes = cpu_to_le32(-1);
		return;
	}

	/* Increase dwell time to receive probe response or detect
	 * beacon from target AP at a noisy air only during connect
	 * command.
	 */
	scan_le->active_time =
		cpu_to_le32(BRCMF_SCAN_JOIN_ACTIVE_DWELL_TIME_MS);
	scan_le->passive_time =
		cpu_to_le32(BRCMF_SCAN_JOIN_PASSIVE_DWELL_TIME_MS);
	/* To sync with presence period of VSDB GO send probe request
	 * more frequently. Probe request will be stopped when it gets
	 * probe response from target AP/GO.
	 */
	scan_le->nprobes =
		cpu_to_le32(BRCMF_SCAN_JOIN_ACTIVE_DWELL_TIME_MS /
			    BRCMF_SCAN_JOIN_PROBE_INTERVAL_MS);
}

void *brcmf_join_params_alloc(struct brcmf_pub *drvr,
			      const struct brcmf_join_target *target,
			      size_t *size)
{
	size_t assoc_offset = offsetof(struct brcmf_join_params, params_le);
	struct brcmf_join_params *params;

	*size = assoc_offset +
		brcmf_assoc_params_size(drvr->join_ver, target->has_chanspec);
	params = kzalloc(*size, GFP_KERNEL);
	if (!params)
		return NULL;

	brcmf_join_fill_ssid(&params->ssid_le, target);
	brcmf_join_fill_assoc((void *)params + assoc_offset, drvr->join_ver,
			      target);

	return params;
}

void *brcmf_ext_join_params_alloc(struct brcmf_pub *drvr,
				  const struct brcmf_join_target *target,
				  size_t *size)
{
	struct brcmf_ext_join_params_le *params;
	u16 version = drvr->join_ver;
	size_t assoc_offset;
	size_t hdr_len = 0;
	void *buf;

	/* A version in front is all that later versions add to this part */
	if (version)
		hdr_len = offsetof(struct brcmf_ext_join_params_v1_le, ssid_le);

	assoc_offset = hdr_len + offsetof(struct brcmf_ext_join_params_le,
					  assoc_le);
	*size = assoc_offset +
		brcmf_assoc_params_size(version, target->has_chanspec);
	buf = kzalloc(*size, GFP_KERNEL);
	if (!buf)
		return NULL;

	if (version)
		*(__le16 *)buf = cpu_to_le16(version);

	params = buf + hdr_len;
	brcmf_join_fill_ssid(&params->ssid_le, target);
	brcmf_join_fill_scan(&params->scan_le, version, target->has_chanspec);
	brcmf_join_fill_assoc(buf + assoc_offset, version, target);

	return buf;
}

int brcmf_join_params_set_version(struct brcmf_pub *drvr, u16 version)
{
	if (version > 3)
		return -EOPNOTSUPP;

	drvr->join_ver = version;
	return 0;
}
