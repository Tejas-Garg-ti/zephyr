/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Vendor-specific API for the TI MSPM33 / AM13 high-speed SAR ADC (HSADC).
 *
 * Use these helpers when the application owns the ADCINT1 interrupt
 * (devicetree property @c ti,no-irq) or reads results of hardware-triggered
 * sequences directly. They do not use the generic adc_read() path.
 *
 * Register offsets are relative to the @c ctrl register block (ADCCTL1 etc.)
 * and the @c result register block, taken from the AM13E230 SDK hardware
 * headers (hw_adc.h, ADC_ADCINTFLGCLR / ADC_ADCINTOVFCLR / ADC_ADCRESULTn).
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_MSPM33_HSADC_H_
#define ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_MSPM33_HSADC_H_

#include <zephyr/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/types.h>

#ifdef __cplusplus
extern "C" {
#endif

/** ADCINTFLGCLR offset from the ctrl register block */
#define TI_HSADC_ADCINTFLGCLR 0x1024U
/** ADCINTOVFCLR offset from the ctrl register block */
#define TI_HSADC_ADCINTOVFCLR 0x102CU
/** Offset of SOC result @p n from the result register block (ADCRESULTn) */
#define TI_HSADC_RESULT(n)    (0x2U * (n))

/**
 * @brief Common prefix of the driver's per-instance config.
 *
 * The HSADC driver config begins with these two members, so the inline helpers
 * below can access the register blocks without the driver-private struct.
 */
struct ti_hsadc_regs_cfg {
	mem_addr_t base;
	mem_addr_t result;
};

/**
 * @brief Read the raw 12-bit result of a start-of-conversion slot.
 *
 * No overflow or valid check is done. Call this from the ADCINT1 interrupt
 * owned by the application, or after a hardware-triggered sequence completes.
 *
 * @param dev  HSADC device.
 * @param soc  SOC index, 0..15.
 *
 * @return Raw conversion result as stored in ADCRESULTn.
 */
static inline uint16_t ti_hsadc_result_raw(const struct device *dev, uint8_t soc)
{
	const struct ti_hsadc_regs_cfg *cfg = dev->config;

	/* ZEPHYR-PORT: plain volatile access keeps this header independent of the
	 * sys_io.h declaration order (sys_read16 clashed when pulled in via gpio.h). */
	return *(volatile uint16_t *)(cfg->result + TI_HSADC_RESULT(soc));
}

/**
 * @brief Clear the ADCINTn flag and its overflow flag.
 *
 * @param dev   HSADC device.
 * @param intn  ADC interrupt number, 1..4. Only ADCINT1 is connected by the
 *              driver, but the clear bits exist for all four.
 */
static inline void ti_hsadc_int_clear(const struct device *dev, uint8_t intn)
{
	const struct ti_hsadc_regs_cfg *cfg = dev->config;
	uint32_t bit = BIT(intn - 1U);

	__ASSERT(intn >= 1U && intn <= 4U, "ADCINT number out of range: %u", intn);

	*(volatile uint32_t *)(cfg->base + TI_HSADC_ADCINTOVFCLR) = bit;
	*(volatile uint32_t *)(cfg->base + TI_HSADC_ADCINTFLGCLR) = bit;
}

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_ADC_ADC_MSPM33_HSADC_H_ */
