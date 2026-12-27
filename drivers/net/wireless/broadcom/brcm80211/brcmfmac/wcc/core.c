// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2022 Broadcom Corporation
 */
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/types.h>
#include <core.h>
#include <bus.h>
#include <fwvid.h>
#include <fwil.h>
#include <fweh.h>
#include <feature.h>
#include <cfg80211.h>

#include "fwil_types.h"
#include "vops.h"

#define BRCMF_WCC_E_AUTH_START		194
#define BRCMF_WCC_E_LAST		213

#define BRCMF_WCC_AUTH_START_RETRIES	20
#define BRCMF_WCC_AUTH_START_DELAY_MS	10

static const struct brcmf_fweh_event_map brcmf_wcc_event_map = {
	.items = {
		{ BRCMF_E_EXT_AUTH_REQ, BRCMF_WCC_E_AUTH_START },
	},
	.n_items = 1
};

static int brcmf_wcc_set_sae_pwd(struct brcmf_if *ifp,
				 struct cfg80211_crypto_settings *crypto)
{
	return brcmf_set_wsec(ifp, crypto->sae_pwd, crypto->sae_pwd_len,
			      BRCMF_WSEC_PASSPHRASE);
}

static int brcmf_wcc_pause_assoc(struct brcmf_if *ifp, u16 event)
{
	struct brcmf_assoc_mgr_cmd_le cmd = {
		.version = cpu_to_le16(BRCMF_ASSOC_MGR_VERSION),
		.length = cpu_to_le16(sizeof(cmd)),
		.cmd = cpu_to_le16(BRCMF_ASSOC_MGR_CMD_PAUSE_ON_EVT),
		.params = cpu_to_le16(event),
	};

	return brcmf_fil_iovar_data_set(ifp, "assoc_mgr_cmd", &cmd,
					sizeof(cmd));
}

static int
brcmf_wcc_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
		  struct cfg80211_mgmt_tx_params *params, u64 cookie)
{
	const struct ieee80211_mgmt *mgmt = (const void *)params->buf;
	struct brcmf_cfg80211_info *cfg = wiphy_to_cfg(wiphy);
	struct brcmf_assoc_mgr_cmd_le *cmd;
	struct brcmf_cfg80211_vif *vif;
	size_t cmd_len;
	int err;

	vif = container_of(wdev, struct brcmf_cfg80211_vif, wdev);

	if (!ieee80211_is_auth(mgmt->frame_control) ||
	    !brcmf_feat_is_enabled(vif->ifp, BRCMF_FEAT_SAE_EXT))
		return brcmf_cfg80211_mgmt_tx(wiphy, wdev, params, cookie);

	cmd_len = sizeof(*cmd) + params->len;
	cmd = kzalloc(cmd_len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	cmd->version = cpu_to_le16(BRCMF_ASSOC_MGR_VERSION);
	cmd->length = cpu_to_le16(params->len);
	cmd->cmd = cpu_to_le16(BRCMF_ASSOC_MGR_CMD_SEND_AUTH);
	memcpy((u8 *)cmd + offsetof(struct brcmf_assoc_mgr_cmd_le, params),
	       params->buf, params->len);

	err = brcmf_fil_iovar_data_set(vif->ifp, "assoc_mgr_cmd", cmd, cmd_len);
	if (err)
		bphy_err(cfg->pub, "failed to send auth frame (%d)\n", err);

	kfree(cmd);
	cfg80211_mgmt_tx_status(wdev, cookie, params->buf, params->len, !err,
				GFP_KERNEL);
	return 0;
}

static int
brcmf_wcc_external_auth(struct wiphy *wiphy, struct net_device *dev,
			struct cfg80211_external_auth_params *params)
{
	struct brcmf_if *ifp = netdev_priv(dev);
	struct brcmf_scb_val_le scbval = {};
	struct brcmf_pub *drvr = ifp->drvr;
	int err;

	switch (params->status) {
	case WLAN_STATUS_SUCCESS:
	case WLAN_STATUS_SAE_HASH_TO_ELEMENT:
	case WLAN_STATUS_SAE_PK:
		err = brcmf_wcc_pause_assoc(ifp, BRCMF_ASSOC_MGR_EVT_NONE);
		if (err)
			bphy_err(drvr, "failed to resume association (%d)\n",
				 err);
		return err;
	default:
		bphy_err(drvr, "external authentication failed: status=%d\n",
			 params->status);
		scbval.val = cpu_to_le32(WLAN_REASON_UNSPECIFIED);
		memcpy(scbval.ea, params->bssid, ETH_ALEN);
		return brcmf_fil_cmd_data_set(ifp, BRCMF_C_DISASSOC, &scbval,
					      sizeof(scbval));
	}
}

static void brcmf_wcc_get_cfg80211_ops(struct brcmf_pub *drvr)
{
	drvr->ops->mgmt_tx = brcmf_wcc_mgmt_tx;
	drvr->ops->external_auth = brcmf_wcc_external_auth;
}

static s32
brcmf_wcc_notify_auth_start(struct brcmf_if *ifp,
			    const struct brcmf_event_msg *e, void *data)
{
	struct brcmf_auth_start_evt_le *evt = data;
	struct cfg80211_external_auth_params params = {};
	struct brcmf_pub *drvr = ifp->drvr;
	int retries = BRCMF_WCC_AUTH_START_RETRIES;
	int err;

	if (e->datalen < sizeof(*evt)) {
		bphy_err(drvr, "auth start event too short (%u)\n",
			 e->datalen);
		return -EINVAL;
	}

	params.action = NL80211_EXTERNAL_AUTH_START;
	params.key_mgmt_suite = WLAN_AKM_SUITE_SAE;
	params.status = WLAN_STATUS_SUCCESS;
	params.ssid.ssid_len = min_t(u32, le32_to_cpu(evt->ssid.SSID_len),
				     IEEE80211_MAX_SSID_LEN);
	memcpy(params.ssid.ssid, evt->ssid.SSID, params.ssid.ssid_len);
	memcpy(params.bssid, e->addr, ETH_ALEN);

	/* The event can arrive before cfg80211 knows who asked for the
	 * connection, which it answers with -EINVAL.
	 */
	do {
		err = cfg80211_external_auth_request(ifp->ndev, &params,
						     GFP_KERNEL);
		if (err != -EINVAL)
			break;
		msleep(BRCMF_WCC_AUTH_START_DELAY_MS);
	} while (--retries);

	if (err) {
		bphy_err(drvr, "external auth request failed (%d)\n", err);
		return err;
	}

	err = brcmf_wcc_pause_assoc(ifp, BRCMF_ASSOC_MGR_EVT_AUTH_RESP);
	if (err)
		bphy_err(drvr, "failed to pause association (%d)\n", err);

	return err;
}

static s32
brcmf_wcc_notify_auth(struct brcmf_if *ifp, const struct brcmf_event_msg *e,
		      void *data)
{
	size_t hdr_len = offsetof(struct ieee80211_mgmt, u);
	struct brcmf_cfg80211_info *cfg = ifp->drvr->config;
	struct ieee80211_mgmt *mgmt;
	struct brcmu_chan ch;
	u32 chanspec;
	s32 freq;
	int err;

	if (e->auth_type != WLAN_AUTH_SAE || !e->datalen)
		return 0;

	err = brcmf_fil_iovar_int_get(ifp, "chanspec", &chanspec);
	if (err) {
		bphy_err(ifp->drvr, "failed to get chanspec (%d)\n", err);
		return err;
	}

	ch.chspec = chanspec;
	cfg->d11inf.decchspec(&ch);
	freq = ieee80211_channel_to_frequency(ch.control_ch_num,
					      brcmf_chan_band_to_nl80211(ch.band));

	mgmt = kzalloc(hdr_len + e->datalen, GFP_KERNEL);
	if (!mgmt)
		return -ENOMEM;

	mgmt->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT |
					  IEEE80211_STYPE_AUTH);
	memcpy(mgmt->da, ifp->mac_addr, ETH_ALEN);
	memcpy(mgmt->sa, e->addr, ETH_ALEN);
	memcpy(mgmt->bssid, e->addr, ETH_ALEN);
	memcpy((u8 *)mgmt + hdr_len, data, e->datalen);

	cfg80211_rx_mgmt(&ifp->vif->wdev, freq, 0, (u8 *)mgmt,
			 hdr_len + e->datalen,
			 NL80211_RXMGMT_FLAG_EXTERNAL_AUTH);
	kfree(mgmt);
	return 0;
}

static void brcmf_wcc_register_event_handlers(struct brcmf_pub *drvr)
{
	struct brcmf_if *ifp = brcmf_get_ifp(drvr, 0);

	if (!brcmf_feat_is_enabled(ifp, BRCMF_FEAT_SAE_EXT))
		return;

	brcmf_fweh_register(drvr, BRCMF_E_EXT_AUTH_REQ,
			    brcmf_wcc_notify_auth_start);
	brcmf_fweh_register(drvr, BRCMF_E_AUTH, brcmf_wcc_notify_auth);
}

static int brcmf_wcc_alloc_fweh_info(struct brcmf_pub *drvr)
{
	struct brcmf_fweh_info *fweh;

	fweh = kzalloc_flex(*fweh, evt_handler, BRCMF_WCC_E_LAST);
	if (!fweh)
		return -ENOMEM;

	fweh->num_event_codes = BRCMF_WCC_E_LAST;
	fweh->event_map = &brcmf_wcc_event_map;
	drvr->fweh = fweh;
	return 0;
}

const struct brcmf_fwvid_ops brcmf_wcc_ops = {
	.set_sae_password = brcmf_wcc_set_sae_pwd,
	.alloc_fweh_info = brcmf_wcc_alloc_fweh_info,
	.get_cfg80211_ops = brcmf_wcc_get_cfg80211_ops,
	.register_event_handlers = brcmf_wcc_register_event_handlers,
};
