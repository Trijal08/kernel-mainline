/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2022 Broadcom Corporation
 */
#ifndef WCC_FWIL_TYPES_H_
#define WCC_FWIL_TYPES_H_

#include <fwil_types.h>

#define BRCMF_ASSOC_MGR_VERSION			0

/* Operations of the "assoc_mgr_cmd" iovar */
#define BRCMF_ASSOC_MGR_CMD_PAUSE_ON_EVT	0
#define BRCMF_ASSOC_MGR_CMD_SEND_AUTH		3

/* Parameters of BRCMF_ASSOC_MGR_CMD_PAUSE_ON_EVT */
#define BRCMF_ASSOC_MGR_EVT_NONE		0
#define BRCMF_ASSOC_MGR_EVT_AUTH_RESP		1

/**
 * struct brcmf_assoc_mgr_cmd_le - payload of the "assoc_mgr_cmd" iovar.
 *
 * @version: version of the iovar.
 * @length: length of the parameters, or of the frame to send.
 * @cmd: requested operation.
 * @params: parameter of the operation, or start of the frame to send.
 */
struct brcmf_assoc_mgr_cmd_le {
	__le16 version;
	__le16 length;
	__le16 cmd;
	__le16 params;
};

/**
 * struct brcmf_auth_start_evt_le - payload of the BRCMF_WCC_E_AUTH_START event.
 *
 * @version: version of the event.
 * @length: length of the payload.
 * @ssid: SSID of the network to authenticate with.
 * @bssid: BSSID of the network to authenticate with.
 * @pad: padding.
 * @key_mgmt_suite: AKM suite selector.
 */
struct brcmf_auth_start_evt_le {
	__le16 version;
	__le16 length;
	struct brcmf_ssid_le ssid;
	u8 bssid[ETH_ALEN];
	u8 pad[2];
	__le32 key_mgmt_suite;
};

#endif /* WCC_FWIL_TYPES_H_ */
