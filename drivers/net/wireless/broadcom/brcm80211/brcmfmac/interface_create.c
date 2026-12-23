// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#include <linux/etherdevice.h>

#include "core.h"
#include "debug.h"
#include "fwil.h"
#include "fwil_types.h"
#include "interface_create.h"

#define BRCMF_INTERFACE_CREATE_VER_1	1
#define BRCMF_INTERFACE_CREATE_VER_2	2
#define BRCMF_INTERFACE_CREATE_VER_3	3

/* flags, version 1 has the interface type in bit 0 */
#define BRCMF_INTERFACE_MAC_USE		BIT(1)

enum brcmf_interface_type {
	BRCMF_INTERFACE_TYPE_STA = 0,
	BRCMF_INTERFACE_TYPE_AP = 1,
};

struct brcmf_interface_create_v1_le {
	__le16 ver;		/* structure version */
	u8 pad1[2];
	__le32 flags;		/* flags for operation */
	u8 mac_addr[ETH_ALEN];	/* MAC address */
	u8 pad2[2];
	__le32 wlc_index;	/* optional for wlc index */
};

struct brcmf_interface_create_v2_le {
	__le16 ver;		/* structure version */
	u8 pad1[2];
	__le32 flags;		/* flags for operation */
	u8 mac_addr[ETH_ALEN];	/* MAC address */
	u8 iftype;		/* type of interface created */
	u8 pad2;
	__le32 wlc_index;	/* optional for wlc index */
};

struct brcmf_interface_create_v3_le {
	__le16 ver;		/* structure version */
	__le16 len;		/* length of structure + data */
	__le16 fixed_len;	/* length of structure */
	u8 iftype;		/* type of interface created */
	u8 wlc_index;		/* optional for wlc index */
	__le32 flags;		/* flags for operation */
	u8 mac_addr[ETH_ALEN];	/* MAC address */
	u8 bssid[ETH_ALEN];	/* optional for BSSID */
	u8 if_index;		/* interface index request */
	u8 pad[3];
	u8 data[];		/* Optional for specific data */
};

static int brcmf_get_first_free_bsscfgidx(struct brcmf_pub *drvr)
{
	int bsscfgidx;

	for (bsscfgidx = 0; bsscfgidx < BRCMF_MAX_IFS; bsscfgidx++) {
		/* bsscfgidx 1 is reserved for legacy P2P */
		if (bsscfgidx == 1)
			continue;
		if (!drvr->iflist[bsscfgidx])
			return bsscfgidx;
	}

	return -ENOMEM;
}

static void brcmf_set_vif_sta_macaddr(struct brcmf_if *ifp, u8 *mac_addr)
{
	u8 mac_idx = ifp->drvr->sta_mac_idx;

	/* set difference MAC address with locally administered bit */
	memcpy(mac_addr, ifp->mac_addr, ETH_ALEN);
	mac_addr[0] |= 0x02;
	mac_addr[3] ^= mac_idx ? 0xC0 : 0xA0;
	mac_idx++;
	mac_idx = mac_idx % 2;
	ifp->drvr->sta_mac_idx = mac_idx;
}

static int brcmf_interface_create(struct brcmf_if *ifp, u32 version,
				  enum brcmf_interface_type iftype,
				  const u8 *macaddr)
{
	struct brcmf_interface_create_v1_le iface_v1 = {};
	struct brcmf_interface_create_v2_le iface_v2 = {};
	struct brcmf_interface_create_v3_le iface_v3 = {};

	switch (version) {
	case BRCMF_INTERFACE_CREATE_VER_1:
		iface_v1.ver = cpu_to_le16(version);
		iface_v1.flags = cpu_to_le32(BRCMF_INTERFACE_MAC_USE | iftype);
		ether_addr_copy(iface_v1.mac_addr, macaddr);
		return brcmf_fil_iovar_data_get(ifp, "interface_create",
						&iface_v1, sizeof(iface_v1));
	case BRCMF_INTERFACE_CREATE_VER_2:
		iface_v2.ver = cpu_to_le16(version);
		iface_v2.flags = cpu_to_le32(BRCMF_INTERFACE_MAC_USE);
		iface_v2.iftype = iftype;
		ether_addr_copy(iface_v2.mac_addr, macaddr);
		return brcmf_fil_iovar_data_get(ifp, "interface_create",
						&iface_v2, sizeof(iface_v2));
	case BRCMF_INTERFACE_CREATE_VER_3:
		iface_v3.ver = cpu_to_le16(version);
		iface_v3.len = cpu_to_le16(sizeof(iface_v3));
		iface_v3.fixed_len = cpu_to_le16(sizeof(iface_v3));
		iface_v3.flags = cpu_to_le32(BRCMF_INTERFACE_MAC_USE);
		iface_v3.iftype = iftype;
		ether_addr_copy(iface_v3.mac_addr, macaddr);
		return brcmf_fil_iovar_data_get(ifp, "interface_create",
						&iface_v3, sizeof(iface_v3));
	default:
		return -EOPNOTSUPP;
	}
}

static int brcmf_cfg80211_request_if(struct brcmf_if *ifp,
				     enum brcmf_interface_type iftype,
				     const u8 *macaddr)
{
	u8 mac_addr[ETH_ALEN] __aligned(2);
	u32 version = 0;
	int err;

	if (macaddr && !is_zero_ether_addr(macaddr))
		memcpy(mac_addr, macaddr, ETH_ALEN);
	else
		brcmf_set_vif_sta_macaddr(ifp, mac_addr);

	err = brcmf_fil_bsscfg_int_query(ifp, "interface_create", &version);
	if (!err) {
		err = brcmf_interface_create(ifp, version, iftype, mac_addr);
	} else {
		/* only newer firmware tells the version it takes */
		version = BRCMF_INTERFACE_CREATE_VER_1;
		err = brcmf_interface_create(ifp, version, iftype, mac_addr);
		if (err) {
			version = BRCMF_INTERFACE_CREATE_VER_2;
			err = brcmf_interface_create(ifp, version, iftype,
						     mac_addr);
		}
	}
	brcmf_dbg(INFO, "interface_create version %u: %d\n", version, err);

	return err;
}

int brcmf_cfg80211_request_sta_if(struct brcmf_if *ifp, const u8 *macaddr)
{
	int err;

	err = brcmf_cfg80211_request_if(ifp, BRCMF_INTERFACE_TYPE_STA, macaddr);
	if (err) {
		bphy_err(ifp->drvr, "station interface creation failed (%d)\n",
			 err);
		return -EIO;
	}

	return 0;
}

int brcmf_cfg80211_request_ap_if(struct brcmf_if *ifp)
{
	struct brcmf_mbss_ssid_le mbss_ssid_le = {};
	int bsscfgidx;
	int err;

	err = brcmf_cfg80211_request_if(ifp, BRCMF_INTERFACE_TYPE_AP, NULL);
	if (!err)
		return 0;

	brcmf_info("Does not support interface_create (%d)\n", err);
	bsscfgidx = brcmf_get_first_free_bsscfgidx(ifp->drvr);
	if (bsscfgidx < 0)
		return bsscfgidx;

	mbss_ssid_le.bsscfgidx = cpu_to_le32(bsscfgidx);
	mbss_ssid_le.SSID_len = cpu_to_le32(5);
	sprintf(mbss_ssid_le.SSID, "ssid%d", bsscfgidx);

	err = brcmf_fil_bsscfg_data_set(ifp, "bsscfg:ssid", &mbss_ssid_le,
					sizeof(mbss_ssid_le));
	if (err < 0)
		bphy_err(ifp->drvr, "setting ssid failed %d\n", err);

	return err;
}
