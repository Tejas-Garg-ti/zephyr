/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/pwm/pwm_ti_am13e2_mcpwm.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include <stdint.h>

#define MCPWM_NODE DT_ALIAS(pwm_test)

/*
 * Register offsets from SDK hw_mcpwm.h. The driver's register struct is private,
 * so the test reads the registers directly through the MMIO base.
 */
#define MCPWM_TBCTL_OFS   0x10U
#define MCPWM_TBPRD_OFS   0x14U
#define MCPWM_CMPC_OFS    0x40U
#define MCPWM_CMPCS_OFS   0x48U
#define MCPWM_SOCEN_OFS   0x60U
#define MCPWM_SOCSEL_OFS  0x64U
#define MCPWM_SOCPER_OFS  0x68U
#define MCPWM_DBCTL_OFS   0xC0U
#define MCPWM_PAIR0_BASE  0x100U
#define MCPWM_AQSFRC_OFS  (MCPWM_PAIR0_BASE + 0x30U) /* pair 0 AQSFRC */
#define MCPWM_CMPA_OFS    0x00U
#define MCPWM_CMPB_OFS    0x08U

static const struct device *dev = DEVICE_DT_GET(MCPWM_NODE);

#define MCPWM_BASE DT_REG_ADDR(MCPWM_NODE)

static inline uint32_t reg_rd(uint32_t ofs)
{
	return sys_read32(MCPWM_BASE + ofs);
}

static void *suite_setup(void)
{
	zassert_true(device_is_ready(dev), "mcpwm4 not ready");
	return NULL;
}

ZTEST_SUITE(pwm_ti_am13e2_mcpwm_ext, NULL, suite_setup, NULL, NULL, NULL);

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_soc_config)
{
	int ret;

	ret = ti_mcpwm_soc_config(dev, 0, 8, 3, true);
	zassert_equal(ret, 0);
	zassert_equal(reg_rd(MCPWM_SOCSEL_OFS) & GENMASK(4, 0), 8U, "SOCA_SEL");
	zassert_equal(reg_rd(MCPWM_SOCPER_OFS) & GENMASK(2, 0), 3U, "SOCA_PERIOD");
	zassert_true((reg_rd(MCPWM_SOCEN_OFS) & BIT(0)) != 0U, "SOCA_ENABLE");

	ret = ti_mcpwm_soc_config(dev, 0, 8, 3, false);
	zassert_equal(ret, 0);
	zassert_true((reg_rd(MCPWM_SOCEN_OFS) & BIT(0)) == 0U, "SOCA disabled");

	zassert_equal(ti_mcpwm_soc_config(dev, 4, 8, 1, true), -EINVAL, "soc out of range");
	zassert_equal(ti_mcpwm_soc_config(dev, 0, 8, 0, true), -EINVAL, "prescale 0 rejected");
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_cmpc)
{
	zassert_equal(ti_mcpwm_set_cmpc(dev, 1234), 0);
	zassert_equal(reg_rd(MCPWM_CMPC_OFS) & GENMASK(15, 0), 1234U, "CMPC");
	zassert_equal(reg_rd(MCPWM_CMPCS_OFS) & GENMASK(15, 0), 1234U, "CMPCS");
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_set_cmp_3ph)
{
	zassert_equal(ti_mcpwm_set_cmp_3ph(dev, 100, 200, 300), 0);
	zassert_equal(reg_rd(MCPWM_PAIR0_BASE + MCPWM_CMPA_OFS), 100U, "U CMPA");
	zassert_equal(reg_rd(MCPWM_PAIR0_BASE + MCPWM_CMPB_OFS), 100U, "U CMPB");
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_aq_force)
{
	zassert_equal(ti_mcpwm_aq_force(dev, TI_MCPWM_AQ_FORCE_LOW), 0);
	zassert_equal(reg_rd(MCPWM_AQSFRC_OFS) & (GENMASK(2, 0) | GENMASK(6, 4)),
		      (1U | (1U << 4)), "pair0 AQSFRC low");

	zassert_equal(ti_mcpwm_aq_force(dev, TI_MCPWM_AQ_FORCE_RELEASE), 0);
	zassert_equal(reg_rd(MCPWM_AQSFRC_OFS) & (GENMASK(2, 0) | GENMASK(6, 4)), 0U,
		      "pair0 AQSFRC released");

	zassert_equal(ti_mcpwm_aq_force(dev, (enum ti_mcpwm_aq_force)99), -EINVAL);
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_db_enable)
{
	zassert_equal(ti_mcpwm_db_enable(dev, true), 0);
	zassert_equal(FIELD_GET(GENMASK(1, 0), reg_rd(MCPWM_DBCTL_OFS)), 3U, "DB full");

	zassert_equal(ti_mcpwm_db_enable(dev, false), 0);
	zassert_equal(FIELD_GET(GENMASK(1, 0), reg_rd(MCPWM_DBCTL_OFS)), 0U, "DB bypass");
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_tb_stop_run)
{
	zassert_equal(ti_mcpwm_tb_stop(dev), 0);
	zassert_equal(FIELD_GET(GENMASK(1, 0), reg_rd(MCPWM_TBCTL_OFS)), 2U, "TB stop");

	zassert_equal(ti_mcpwm_tb_run(dev), 0);
	zassert_not_equal(FIELD_GET(GENMASK(1, 0), reg_rd(MCPWM_TBCTL_OFS)), 2U, "TB run");
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_set_period)
{
	zassert_equal(ti_mcpwm_set_period(dev, 2000), 0);
	zassert_equal(reg_rd(MCPWM_TBPRD_OFS) & GENMASK(15, 0), 2000U, "TBPRD");
	zassert_equal(ti_mcpwm_set_period(dev, 0), -EINVAL);
}

ZTEST(pwm_ti_am13e2_mcpwm_ext, test_tz_ost_int_clear)
{
	/* INTCLR is write-to-clear; no readback check. Return code only. */
	zassert_equal(ti_mcpwm_tz_ost_int_clear(dev), 0);
}
