/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2026 Trijal Saha
 */

#ifndef BRCMFMAC_FTM_H
#define BRCMFMAC_FTM_H

#include <linux/mutex.h>

struct brcmf_cfg80211_info;
struct brcmf_if;
struct brcmf_event_msg;
struct cfg80211_pmsr_request;
struct wiphy;
struct wireless_dev;

/**
 * struct brcmf_ftm - peer measurement state
 *
 * @lock: protects the other members.
 * @req: the request that is being measured, NULL when idle.
 * @pending: peers of @req without a final result, by index.
 */
struct brcmf_ftm {
	struct mutex lock;
	struct cfg80211_pmsr_request *req;
	unsigned long pending;
};

void brcmf_ftm_attach(struct brcmf_cfg80211_info *cfg, struct brcmf_if *ifp);
int brcmf_ftm_start(struct wiphy *wiphy, struct wireless_dev *wdev,
		    struct cfg80211_pmsr_request *req);
void brcmf_ftm_abort(struct wiphy *wiphy, struct wireless_dev *wdev,
		     struct cfg80211_pmsr_request *req);
int brcmf_ftm_event(struct brcmf_if *ifp,
		    const struct brcmf_event_msg *e, void *data);

#endif /* BRCMFMAC_FTM_H */
