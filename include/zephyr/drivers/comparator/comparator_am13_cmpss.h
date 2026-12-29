/*
 * Copyright (c) 2026 Texas Instruments Incorporated
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_COMPARATOR_AM13_CMPSS_H_
#define ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_COMPARATOR_AM13_CMPSS_H_

#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Vendor API of the TI AM13 CMPSS comparator (ti,am13-cmpss-comparator).
 *
 * These calls are for the motor control fast path. They access the registers of a single
 * comparator directly, without the locking and the callback machinery of the generic
 * comparator API.
 */

/**
 * @brief Set the internal DAC value of the high comparator.
 *
 * The value is written to the DAC shadow register (DACHVALS). It becomes active on the
 * system clock or, if ti,dac-load-sync is set on the module, on the MCPWMSYNCPER event
 * selected by ti,pwm-sync-source.
 *
 * @param dev Comparator device (a high comparator).
 * @param val 12-bit DAC value, 0 to 4095.
 *
 * @retval 0 on success.
 * @retval -EINVAL if dev is a low comparator or val is out of range.
 * @retval -ENOTSUP if ti,negative-input is "pin" (the DAC is not used).
 */
int ti_cmpss_set_dac_high(const struct device *dev, uint16_t val);

/**
 * @brief Read the filtered (digital filter) output of the comparator.
 *
 * @param dev Comparator device.
 *
 * @return 1 if the filtered output is high, 0 if it is low.
 */
int ti_cmpss_get_filtered_status(const struct device *dev);

/**
 * @brief Clear the latched digital filter output of the comparator.
 *
 * @param dev Comparator device.
 *
 * @retval 0 always.
 */
int ti_cmpss_clear_latch(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_COMPARATOR_COMPARATOR_AM13_CMPSS_H_ */
