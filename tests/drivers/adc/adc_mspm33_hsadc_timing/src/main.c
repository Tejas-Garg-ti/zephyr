/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 * SPDX-License-Identifier: Apache-2.0
 *
 * HSADC timing check (no scope needed). MCPWM4 runs 50 kHz up-down and SOCA
 * triggers ADC0 seq0. The test connects IRQ 8 itself (ti,no-irq), counts
 * ADCINT1 events over a window and measures the interval with the DWT cycle
 * counter. Expected at 50 kHz: ~50000 events/s and ~4000 cycles (200 MHz).
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/ztest.h>
#include <zephyr/drivers/pwm/pwm_ti_am13e2_mcpwm.h>
#include <zephyr/drivers/adc/adc_mspm33_hsadc.h>
#include <zephyr/arch/cpu.h>

#define ADC_NODE  DT_NODELABEL(adc0)
#define PWM_NODE  DT_NODELABEL(mcpwm4)
#define ADC_IRQ   DT_IRQN(ADC_NODE)

#define TB_PERIOD      2000U             /* up-down: 2000 ticks @200 MHz = 50 kHz */
#define TB_PERIOD_MS_DIVISOR 1U
#define WINDOW_MS      1000U
#define EXPECT_HZ      50000U
#define TOLERANCE_PCT  2U

static const struct device *const adc_dev = DEVICE_DT_GET(ADC_NODE);
static const struct device *const pwm_dev = DEVICE_DT_GET(PWM_NODE);

static volatile uint32_t isr_count;
static volatile uint32_t last_cyc;
static volatile uint32_t min_dt = UINT32_MAX;
static volatile uint32_t max_dt;
static volatile uint64_t sum_dt;

static void adc_int1_isr(const void *arg)
{
	ARG_UNUSED(arg);
	uint32_t now = k_cycle_get_32();

	if (isr_count > 0U) {
		uint32_t dt = now - last_cyc;

		if (dt < min_dt) {
			min_dt = dt;
		}
		if (dt > max_dt) {
			max_dt = dt;
		}
		sum_dt += dt;
	}
	last_cyc = now;
	isr_count++;

	ti_hsadc_int_clear(adc_dev, 1);
}

static void *suite_setup(void)
{
	zassert_true(device_is_ready(adc_dev), "adc0 not ready");
	zassert_true(device_is_ready(pwm_dev), "mcpwm4 not ready");
	return NULL;
}

ZTEST_SUITE(adc_hsadc_timing, NULL, suite_setup, NULL, NULL, NULL);

ZTEST(adc_hsadc_timing, test_pwm_triggered_int1_rate)
{
	uint32_t count;
	uint32_t mean;

	zassert_equal(ti_mcpwm_tb_stop(pwm_dev), 0);
	zassert_equal(ti_mcpwm_set_period(pwm_dev, TB_PERIOD), 0);

	isr_count = 0U;
	min_dt = UINT32_MAX;
	max_dt = 0U;
	sum_dt = 0U;

	IRQ_CONNECT(ADC_IRQ, 0, adc_int1_isr, NULL, 0);
	irq_enable(ADC_IRQ);

	zassert_equal(ti_mcpwm_tb_run(pwm_dev), 0);
	k_msleep(WINDOW_MS);
	zassert_equal(ti_mcpwm_tb_stop(pwm_dev), 0);
	irq_disable(ADC_IRQ);

	count = isr_count;
	mean = isr_count > 1U ? (uint32_t)(sum_dt / (isr_count - 1U)) : 0U;

	printk("HSADC timing: events=%u (expect ~%u/s) interval cycles min=%u mean=%u max=%u\n",
	       count, EXPECT_HZ, min_dt, mean, max_dt);

	/* Rate within tolerance of 50 kHz over the window */
	uint32_t expect = EXPECT_HZ * WINDOW_MS / 1000U;
	uint32_t lo = expect - (expect * TOLERANCE_PCT / 100U);
	uint32_t hi = expect + (expect * TOLERANCE_PCT / 100U);

	zassert_true(count >= lo && count <= hi, "INT1 count %u outside [%u,%u]", count, lo, hi);
}
