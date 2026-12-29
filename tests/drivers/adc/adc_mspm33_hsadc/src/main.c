/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/adc_mspm33_hsadc.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>

#define ADC_NODE DT_NODELABEL(adc0)
#define ADC_CTRL DT_REG_ADDR_BY_NAME(ADC_NODE, ctrl)

/* Offsets from the AM13E230 SDK hw_adc.h (ADC_ADCCTL2, ADC_ADCSEQ1CONFIG, ...) */
#define TEST_ADCCTL2 0x1004U
#define TEST_SEQCFG0 0x1324U

static const struct device *const adc_dev = DEVICE_DT_GET(ADC_NODE);

ZTEST(mspm33_hsadc, test_prescale_raw)
{
	/* ti,clk-prescale-raw = <3> selects PRESCALE = 3 (/2.5, unverified) */
	uint32_t val = sys_read32(ADC_CTRL + TEST_ADCCTL2);

	zassert_equal(val & 0xFU, 3U, "ADCCTL2.PRESCALE is %u", val & 0xFU);
}

ZTEST(mspm33_hsadc, test_seq0_registers)
{
	uint32_t cfg = sys_read32(ADC_CTRL + TEST_SEQCFG0);

	zassert_equal((cfg >> 20) & 0x1FU, 22U, "TRIGSEL");
	zassert_equal(cfg & 0xFFU, 18U, "ACQPS");
	zassert_equal((cfg >> 15) & 0xFU, 0U, "SEQSTART");
	zassert_equal(cfg & BIT(9), 0U, "SAMPCAPRESETDISABLE must be 0 with ti,sample-cap-reset");
	zassert_not_equal(cfg & BIT(31), 0U, "SEQENABLE");
}

ZTEST(mspm33_hsadc, test_no_irq_read_is_not_supported)
{
	uint16_t buf[1];
	struct adc_sequence seq = {
		.channels = BIT(11),
		.buffer = buf,
		.buffer_size = sizeof(buf),
		.resolution = 12,
	};

	/* ti,no-irq owns ADCINT1 in the application, so adc_read() must refuse */
	zassert_equal(adc_read(adc_dev, &seq), -ENOTSUP);
}

ZTEST(mspm33_hsadc, test_inline_helpers)
{
	/* Compile-time and runtime check that the vendor helpers link and run */
	(void)ti_hsadc_result_raw(adc_dev, 0);
	ti_hsadc_int_clear(adc_dev, 1);
}

ZTEST_SUITE(mspm33_hsadc, NULL, NULL, NULL, NULL, NULL);
