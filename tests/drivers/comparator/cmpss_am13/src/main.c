/*
 * Copyright (c) 2026 Texas Instruments Incorporated
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/comparator.h>
#include <zephyr/drivers/comparator/comparator_am13_cmpss.h>
#include <zephyr/drivers/syscon.h>

#include <zephyr/ztest.h>

#include <soc_sysctl.h>

#define CMPH0 DT_NODELABEL(cmpss0_h)
#define CMPH1 DT_NODELABEL(cmpss1_h)
#define CMPH2 DT_NODELABEL(cmpss2_h)

static const struct device *sysctl = DEVICE_DT_GET(DT_NODELABEL(sysctl));

/* CMPHPMXSEL: CMP0[2:0] CMP1[5:3] CMP2[8:6] CMP3[11:9] */
ZTEST(cmpss_am13, test_positive_input_mux)
{
	uint32_t val = 0;

	zassert_equal(0, syscon_read_reg(sysctl, SYSCTL_CMPHPMXSEL_OFFSET, &val));
	zassert_equal(3U, (val >> 6) & 0x7U, "CMPSS2 HP mux");
	zassert_equal(2U, (val >> 3) & 0x7U, "CMPSS1 HP mux");
	zassert_equal(0U, val & 0x7U, "CMPSS0 HP mux");
}

ZTEST(cmpss_am13, test_dac_set_high)
{
	const struct device *dev = DEVICE_DT_GET(CMPH2);

	zassert_equal(0, ti_cmpss_set_dac_high(dev, 1800));
	zassert_equal(-EINVAL, ti_cmpss_set_dac_high(dev, 4096));
}

ZTEST(cmpss_am13, test_clear_latch)
{
	zassert_equal(0, ti_cmpss_clear_latch(DEVICE_DT_GET(CMPH0)));
}

ZTEST_SUITE(cmpss_am13, NULL, NULL, NULL, NULL, NULL);
