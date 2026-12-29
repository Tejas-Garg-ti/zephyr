# Texas Instruments AM13E MCU Series
#
# Copyright (c) 2026 Texas Instruments Incorporated
#
# SPDX-License-Identifier: Apache-2.0

zephyr_include_directories(.)
zephyr_include_directories(../../mspm_am13)

zephyr_sources_ifdef(CONFIG_ARM_MPU mpu_regions.c)
zephyr_sources(../../mspm_am13/soc_peripheral_delay.c)
zephyr_sources_ifdef(CONFIG_ARMV8_M_CDE_CP0 soc_cde.c)
add_subdirectory(../../mspm_am13 mspm_am13)
add_subdirectory_ifdef(CONFIG_TI_AM13_CMPSS cmpss)
