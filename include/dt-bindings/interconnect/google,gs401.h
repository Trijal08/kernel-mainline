/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Interconnect IDs for Google GS401.
 */

#ifndef __DT_BINDINGS_INTERCONNECT_GOOGLE_GS401_H
#define __DT_BINDINGS_INTERCONNECT_GOOGLE_GS401_H

#define GS401_BTS_MASTER_ISPFE		0
#define GS401_BTS_SLAVE_MIF		1
#define GS401_BTS_MASTER_MFC		2
#define GS401_BTS_MASTER_DISP		3
#define GS401_BTS_MASTER_BIGWAVE	4
#define GS401_BTS_MASTER_BECORE	5
#define GS401_BTS_MASTER_G3D		6

/* MFC workload floors; zero selects the 100 MHz workload. */
#define GS401_BTS_MFC_310		(1 << 0)
#define GS401_BTS_MFC_400		(1 << 1)
#define GS401_BTS_MFC_465		(1 << 2)
#define GS401_BTS_MFC_664		(1 << 3)
#define GS401_BTS_MFC_664_10BIT	(1 << 4)
#define GS401_BTS_MFC_711		(1 << 5)
#define GS401_BTS_MFC_711_MAX		(1 << 6)

/* A large panel at a high refresh rate, which has little time for a line. */
#define GS401_BTS_DISP_URGENT		(1 << 0)

#endif /* __DT_BINDINGS_INTERCONNECT_GOOGLE_GS401_H */
