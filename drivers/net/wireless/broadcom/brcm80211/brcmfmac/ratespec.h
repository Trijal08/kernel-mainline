/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2023 Daniel Berlin
 */

#ifndef BRCMFMAC_RATESPEC_H
#define BRCMFMAC_RATESPEC_H

#include <linux/bits.h>

/* The rate itself: in 500 kbps for legacy rates, the MCS for HT, the number of
 * streams and the MCS from VHT on
 */
#define BRCMF_RSPEC_HT_MCS		GENMASK(6, 0)
#define BRCMF_RSPEC_MCS			GENMASK(3, 0)
#define BRCMF_RSPEC_NSS			GENMASK(7, 4)

/* LTF and guard interval of HE and EHT */
#define BRCMF_RSPEC_LTF_GI		GENMASK(11, 10)
#define  BRCMF_RSPEC_HE_1X_LTF_GI_0_8	0
#define  BRCMF_RSPEC_HE_2X_LTF_GI_0_8	1
#define  BRCMF_RSPEC_HE_2X_LTF_GI_1_6	2
#define  BRCMF_RSPEC_HE_4X_LTF_GI_3_2	3
#define  BRCMF_RSPEC_EHT_2X_LTF_GI_0_8	0
#define  BRCMF_RSPEC_EHT_2X_LTF_GI_1_6	1
#define  BRCMF_RSPEC_EHT_4X_LTF_GI_0_8	2
#define  BRCMF_RSPEC_EHT_4X_LTF_GI_3_2	3

#define BRCMF_RSPEC_BW			GENMASK(18, 16)
#define  BRCMF_RSPEC_BW_20MHZ		1
#define  BRCMF_RSPEC_BW_40MHZ		2
#define  BRCMF_RSPEC_BW_80MHZ		3
#define  BRCMF_RSPEC_BW_160MHZ		4
#define  BRCMF_RSPEC_BW_320MHZ		6

#define BRCMF_RSPEC_DCM			BIT(19)

#define BRCMF_RSPEC_ENCODING		GENMASK(26, 24)
#define  BRCMF_RSPEC_ENCODING_LEGACY	0
#define  BRCMF_RSPEC_ENCODING_HT	1
#define  BRCMF_RSPEC_ENCODING_VHT	2
#define  BRCMF_RSPEC_ENCODING_HE	3
#define  BRCMF_RSPEC_ENCODING_EHT	4

#endif /* BRCMFMAC_RATESPEC_H */
