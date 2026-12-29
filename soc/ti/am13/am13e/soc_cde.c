/*
 * Copyright (c) 2026 Texas Instruments Incorporated
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <cmsis_core_m_defaults.h>

/*
 * ZEPHYR-PORT: the arch only enables CP10/CP11 (FPU). The Custom Datapath
 * Extension lives on CP0 and must be enabled by the SoC before any CDE
 * instruction runs (see ARMV8_M_CDE_CP0 help text). Matches the SDK value
 * CPACR = 0x00300003: CP0 and CP10 full access, CP11 left at reset.
 */
void soc_early_init_hook(void)
{
	SCB->CPACR |= (0x3U << 0);   /* CP0: CDE coprocessor, full access */
}
