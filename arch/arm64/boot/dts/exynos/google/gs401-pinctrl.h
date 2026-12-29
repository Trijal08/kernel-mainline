/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pinctrl binding constants for GS401
 *
 * Copyright 2020-2023 Google LLC
 */

#ifndef __DTS_ARM64_SAMSUNG_EXYNOS_GOOGLE_PINCTRL_GS401_H__
#define __DTS_ARM64_SAMSUNG_EXYNOS_GOOGLE_PINCTRL_GS401_H__

#define GS401_PIN_PULL_NONE		0
#define GS401_PIN_PULL_UP		3

#define GS401_PIN_DRV_2_5_MA		0
#define GS401_PIN_DRV_X3		2
#define GS401_PIN_DRV_X4		3

#define GS401_PIN_PDN_PREV		3

#define GS401_PIN_FUNC_OUTPUT		1
#define GS401_PIN_FUNC_2		2
#define GS401_PIN_FUNC_3		3
#define GS401_PIN_FUNC_EINT		0xf

#endif /* __DTS_ARM64_SAMSUNG_EXYNOS_GOOGLE_PINCTRL_GS401_H__ */
