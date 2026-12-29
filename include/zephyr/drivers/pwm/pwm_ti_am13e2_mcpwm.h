/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_
#define ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** TZCBCOSTFLAG / TZCBCOSTCLR: CBC TZ1-TZ8 in bits 0-7, OST TZ1-TZ8 in 16-23 */
#define TI_MCPWM_TZ_FLAG_CBC(n) BIT((n))
#define TI_MCPWM_TZ_FLAG_OST(n) BIT(16 + (n))
#define TI_MCPWM_TZ_FLAG_CBC_ALL GENMASK(7, 0)
#define TI_MCPWM_TZ_FLAG_OST_ALL GENMASK(23, 16)
#define TI_MCPWM_TZ_FLAG_ALL     (TI_MCPWM_TZ_FLAG_CBC_ALL | TI_MCPWM_TZ_FLAG_OST_ALL)

/**
 * @brief Read sticky trip-zone source flags (TZCBCOSTFLAG).
 *
 * @param dev MCPWM device
 * @return Flag bitmask, or 0 if @p dev is not a TI MCPWM instance
 */
uint32_t ti_mcpwm_tz_flag_get(const struct device *dev);

/**
 * @brief Clear selected trip-zone source flags (TZCBCOSTCLR).
 *
 * @param dev   MCPWM device
 * @param flags Bitmask of TI_MCPWM_TZ_FLAG_* values to clear
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_flag_clear(const struct device *dev, uint32_t flags);

/**
 * @brief Release a latched one-shot trip.
 *
 * Clears INTCLR[OST] and all OST bits in TZCBCOSTCLR. Call only after the
 * trip source is inactive (TRM).
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_ost_clear(const struct device *dev);

/**
 * @brief Clear cycle-by-cycle interrupt flag (INTCLR[CBC]).
 *
 * Does not by itself clear the CBC output latch; that follows CBCPULSE
 * when the fault is gone.
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_cbc_int_clear(const struct device *dev);

/**
 * @brief Enable/disable TZ1-TZ8 as OST/CBC sources (TZSEL only).
 *
 * Use to park trip sources (masks 0) while reprogramming PWMXBAR/INPUTXBAR,
 * then restore masks. Actions and CBC clear mode stay as programmed at init.
 *
 * @param dev      MCPWM device
 * @param ost_mask Bit0 = TZ1 … bit7 = TZ8 as OST
 * @param cbc_mask Bit0 = TZ1 … bit7 = TZ8 as CBC
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_sources_set(const struct device *dev, uint8_t ost_mask, uint8_t cbc_mask);

/*
 * Device model: one MCPWM instance is one device with three PWM pairs
 * (channels 0..5 = PWM1A, PWM1B, PWM2A, PWM2B, PWM3A, PWM3B). The pairs
 * share one time base (TBCTL/TBPRD), dead-band, trip-zone, SOC and one
 * TBCLKSYNC refcount, so a single device is the natural unit. Three
 * separate devices would duplicate those shared blocks and fight over them.
 */

/** Software force mode for all outputs of an instance (AQSFRC). */
enum ti_mcpwm_aq_force {
	/** Release software force; AQ actions drive the outputs again. */
	TI_MCPWM_AQ_FORCE_RELEASE = 0,
	/** Continuous software force low on all A and B outputs. */
	TI_MCPWM_AQ_FORCE_LOW,
	/** Same encoding as LOW; see QUESTIONS (brake path not confirmed). */
	TI_MCPWM_AQ_FORCE_BRAKE,
};

/**
 * @brief Program the start-of-conversion (SOC) block.
 *
 * @param dev  MCPWM device
 * @param soc  0..3 for SOCA..SOCD
 * @param src  SOC source select, 0..31 (8 = TBCTR_U_CMPC)
 * @param prescale Events per SOC, 1..7
 * @param en   Enable (true) or disable (false) this SOC
 * @return 0 on success, -EINVAL on invalid argument
 */
int ti_mcpwm_soc_config(const struct device *dev, uint8_t soc, uint8_t src, uint8_t prescale,
			bool en);

/**
 * @brief Write the CMPC shadow register (CMPCS).
 *
 * Loads on CTR = 0 (CMPCTL.LOADCMODE = 0). Not inline: see QUESTIONS.
 *
 * @param dev MCPWM device
 * @param v   Compare value, 16-bit counts
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_set_cmpc(const struct device *dev, uint16_t v);

/**
 * @brief Write the three phase compare values to the A and B shadows.
 *
 * Phase U goes to pair 1 (PWM1), V to pair 2 (PWM2), W to pair 3 (PWM3).
 * Both CMPA and CMPB of a pair get the same value. Not inline: see QUESTIONS.
 *
 * @param dev MCPWM device
 * @param u   Phase U compare, counts
 * @param v   Phase V compare, counts
 * @param w   Phase W compare, counts
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_set_cmp_3ph(const struct device *dev, uint16_t u, uint16_t v, uint16_t w);

/**
 * @brief Force all outputs of the instance via AQSFRC.
 *
 * @param dev  MCPWM device
 * @param mode TI_MCPWM_AQ_FORCE_* value
 * @return 0 on success, -EINVAL on invalid device or mode
 */
int ti_mcpwm_aq_force(const struct device *dev, enum ti_mcpwm_aq_force mode);

/**
 * @brief Enable or bypass the dead-band block (DBCTL.OUT_MODE).
 *
 * Enable selects the full RED/FED mode. DBRED/DBFED values come from DT.
 *
 * @param dev MCPWM device
 * @param en  true to enable dead-band, false to bypass
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_db_enable(const struct device *dev, bool en);

/**
 * @brief Stop the time base (TBCTL.CTRMODE = STOP_FREEZE).
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tb_stop(const struct device *dev);

/**
 * @brief Restart the time base in the mode chosen at init (up-down if the
 * DT "symmetric" property is set, otherwise up count).
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tb_run(const struct device *dev);

/**
 * @brief Set the time base period (TBPRD and TBPRDS).
 *
 * @param dev   MCPWM device
 * @param tbprd Period in TBCLK ticks, 1..65535
 * @return 0 on success, -EINVAL on invalid argument
 */
int ti_mcpwm_set_period(const struct device *dev, uint16_t tbprd);

/**
 * @brief Clear only the one-shot trip interrupt flag (INTCLR.OST).
 *
 * Unlike ti_mcpwm_tz_ost_clear(), this does not touch TZCBCOSTCLR.
 *
 * @param dev MCPWM device
 * @return 0 on success, -EINVAL if @p dev is invalid
 */
int ti_mcpwm_tz_ost_int_clear(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_PWM_PWM_TI_AM13E2_MCPWM_H_ */
