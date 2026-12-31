/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Texas Instruments
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/mspm0_clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/drivers/pwm/pwm_ti_am13e2_mcpwm.h>
#include <zephyr/drivers/syscon.h>
#include <zephyr/dt-bindings/misc/ti_mspm_sysctl.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <soc.h>

LOG_MODULE_REGISTER(ti_mcpwm);

#define DT_DRV_COMPAT ti_am13e2_mcpwm

#define TI_MCPWM_PERIOD_CYCLES_MAX (0xFFFF)
#define TI_MCPWM_NUM_CHANNELS      (6)
#define TI_MCPWM_NUM_PAIRS         (3)

#define TI_MCPWM_SYSCTL_PWREN_KEY  (0x26U << 24)
#define TI_MCPWM_SYSCTL_RSTCTL_KEY (0xB1U << 24)

/* Pair register block bases relative to MCPWM instance */
#define TI_MCPWM_PAIR_OFFSET(pair) (0x100U + ((pair) * 0x200U))

struct ti_mcpwm_pair_regs {
	volatile uint32_t CMPA;     /**< Counter-Compare A, offset: 0x00 */
	volatile uint32_t CMPAS;    /**< Counter-Compare A Shadow, offset: 0x04 */
	volatile uint32_t CMPB;     /**< Counter-Compare B, offset: 0x08 */
	volatile uint32_t CMPBS;    /**< Counter-Compare B Shadow, offset: 0x0C */
	uint8_t RESERVED_0[0x10];   /**< Reserved, offset: 0x10 - 0x1C */
	volatile uint32_t AQCTLA;   /**< AQ Control A, offset: 0x20 */
	volatile uint32_t AQCTLAS;  /**< AQ Control A Shadow, offset: 0x24 */
	volatile uint32_t AQCTLB;   /**< AQ Control B, offset: 0x28 */
	volatile uint32_t AQCTLBS;  /**< AQ Control B Shadow, offset: 0x2C */
	volatile uint32_t AQSFRC;   /**< AQ Software Force, offset: 0x30 */
	volatile uint32_t AQOTSFRC; /**< AQ One-Time Software Force, offset: 0x34 */
};

/* Offsets verified against SDK hw_mcpwm.h (MCPWM_TBCTR 0x28, MCPWM_CMPC 0x40, ... MCPWM_SOCCLR 0x74) */
struct ti_mcpwm_regs {
	uint8_t RESERVED_0[0x10]; /**< Reserved, offset: 0x00 - 0x0C */
	volatile uint32_t TBCTL;  /**< Time-Base Control, offset: 0x10 */
	volatile uint32_t TBPRD;  /**< Time-Base Period, offset: 0x14 */
	volatile uint32_t TBPRDS; /**< Time-Base Period Shadow, offset: 0x18 */
	uint8_t RESERVED_1[0x0C]; /**< Reserved, offset: 0x1C - 0x27 */
	volatile uint32_t TBCTR;  /**< Time-Base Counter, offset: 0x28 */
	uint8_t RESERVED_2[0x04]; /**< Reserved, offset: 0x2C */
	volatile uint32_t CMPCTL; /**< Counter-Compare Control, offset: 0x30 */
	uint8_t RESERVED_3[0x0C]; /**< Reserved, offset: 0x34 - 0x3F */
	volatile uint32_t CMPC;   /**< Counter-Compare C, offset: 0x40 */
	volatile uint32_t CMPD;   /**< Counter-Compare D, offset: 0x44 */
	volatile uint32_t CMPCS;  /**< Counter-Compare C Shadow, offset: 0x48 */
	volatile uint32_t CMPDS;  /**< Counter-Compare D Shadow, offset: 0x4C */
	volatile uint32_t AQCTL;  /**< Action Qualifier Control, offset: 0x50 */
	uint8_t RESERVED_4[0x0C]; /**< Reserved, offset: 0x54 - 0x5F */
	volatile uint32_t SOCEN;     /**< SOC enable, offset: 0x60 */
	volatile uint32_t SOCSEL;    /**< SOC source select, offset: 0x64 */
	volatile uint32_t SOCPERIOD; /**< SOC period, offset: 0x68 */
	volatile uint32_t SOCCNT;    /**< SOC counter, offset: 0x6C */
	volatile uint32_t SOCFLAG;   /**< SOC flag, offset: 0x70 */
	volatile uint32_t SOCCLR;    /**< SOC clear, offset: 0x74 */
	uint8_t RESERVED_5[0x18]; /**< Reserved, offset: 0x78 - 0x8F */
	volatile uint32_t INTEN;  /**< Interrupt Enable, offset: 0x90 */
	volatile uint32_t INTFLAG; /**< Interrupt Flag, offset: 0x94 */
	volatile uint32_t INTCLR; /**< Interrupt Clear, offset: 0x98 */
	volatile uint32_t INTFRC; /**< Interrupt Force, offset: 0x9C */
	volatile uint32_t TZSEL;  /**< Trip Zone Select, offset: 0xA0 */
	uint8_t RESERVED_6[0x08]; /**< Reserved, offset: 0xA4 - 0xAB */
	volatile uint32_t TZCTL;  /**< Trip Zone Control, offset: 0xAC */
	volatile uint32_t TZCBCOSTFLAG; /**< TZ CBC/OST Flags, offset: 0xB0 */
	volatile uint32_t TZCBCOSTCLR;  /**< TZ CBC/OST Flag Clear, offset: 0xB4 */
	uint8_t RESERVED_7[0x08]; /**< Reserved, offset: 0xB8 - 0xBF */
	volatile uint32_t DBCTL;  /**< Dead-Band Control, offset: 0xC0 */
	uint8_t RESERVED_8[0x0C]; /**< Reserved, offset: 0xC4 - 0xCF */
	volatile uint32_t DBFED;  /**< Dead-Band Falling-Edge Delay, offset: 0xD0 */
	volatile uint32_t DBRED;  /**< Dead-Band Rising-Edge Delay, offset: 0xD4 */
	volatile uint32_t DBFEDS; /**< DBFED Shadow, offset: 0xD8 */
	volatile uint32_t DBREDS; /**< DBRED Shadow, offset: 0xDC */
};

/* SOC block: SOCEN bit per SOC (A=0..D=3); SOCSEL/SOCPERIOD fields at 8*soc */
#define TI_MCPWM_SOC_COUNT           (4)
#define TI_MCPWM_SOC_SRC_MASK        GENMASK(4, 0)
#define TI_MCPWM_SOC_SRC_TBCTR_U_CMPC (8)
#define TI_MCPWM_SOC_PERIOD_MASK     GENMASK(2, 0)
#define TI_MCPWM_SOC_FIELD_SHIFT(soc) ((soc) * 8U)

/* CMPCTL.LOADCMODE — shadow-to-active load for CMPC/CMPD (bits 25:24) */
#define TI_MCPWM_CMPCTL_LOADCMODE GENMASK(25, 24)

/* TBCTL */
#define TI_MCPWM_TBCTL_CTRMODE         GENMASK(1, 0)
#define TI_MCPWM_TBCTL_CTRMODE_UP      (0)
#define TI_MCPWM_TBCTL_CTRMODE_UP_DOWN (1)
#define TI_MCPWM_TBCTL_CTRMODE_STOP    (2)
#define TI_MCPWM_TBCTL_CLKDIV          GENMASK(5, 2)
#define TI_MCPWM_TBCTL_CLKDIV_MAX      (15)
#define TI_MCPWM_TBCTL_PRDLD           BIT(8)
#define TI_MCPWM_TBCTL_FREE_SOFT       GENMASK(21, 20)
#define TI_MCPWM_TBCTL_FREE_SOFT_RUN   (2)

/* CMPCTL — shadow-to-active load mode per compare (0 = load on CTR=0) */
#define TI_MCPWM_CMPCTL_LOAD_ZERO      (0)
#define TI_MCPWM_CMPCTL_PWM1_LOADAMODE GENMASK(1, 0)
#define TI_MCPWM_CMPCTL_PWM1_LOADBMODE GENMASK(3, 2)
#define TI_MCPWM_CMPCTL_PWM2_LOADAMODE GENMASK(9, 8)
#define TI_MCPWM_CMPCTL_PWM2_LOADBMODE GENMASK(11, 10)
#define TI_MCPWM_CMPCTL_PWM3_LOADAMODE GENMASK(17, 16)
#define TI_MCPWM_CMPCTL_PWM3_LOADBMODE GENMASK(19, 18)

/* AQCTL — shadow-to-active load mode per AQ (0 = load on CTR=0) */
#define TI_MCPWM_AQCTL_LOAD_ZERO      (0)
#define TI_MCPWM_AQCTL_PWM1_LDAQAMODE GENMASK(1, 0)
#define TI_MCPWM_AQCTL_PWM1_LDAQBMODE GENMASK(3, 2)
#define TI_MCPWM_AQCTL_PWM2_LDAQAMODE GENMASK(9, 8)
#define TI_MCPWM_AQCTL_PWM2_LDAQBMODE GENMASK(11, 10)
#define TI_MCPWM_AQCTL_PWM3_LDAQAMODE GENMASK(17, 16)
#define TI_MCPWM_AQCTL_PWM3_LDAQBMODE GENMASK(19, 18)

/* AQCTLA / AQCTLB action fields (same layout for all pairs) */
#define TI_MCPWM_AQCTL_ZRO           GENMASK(1, 0)
#define TI_MCPWM_AQCTL_PRD           GENMASK(3, 2)
#define TI_MCPWM_AQCTL_CAU           GENMASK(5, 4)
#define TI_MCPWM_AQCTL_CAD           GENMASK(7, 6)
#define TI_MCPWM_AQCTL_CBU           GENMASK(9, 8)
#define TI_MCPWM_AQCTL_CBD           GENMASK(11, 10)
#define TI_MCPWM_AQCTL_FLD_NO_CHANGE (0)
#define TI_MCPWM_AQCTL_FLD_CLR       (1)
#define TI_MCPWM_AQCTL_FLD_SET       (2)
#define TI_MCPWM_AQCTL_FLD_TOGGLE    (3)

/* AQSFRC — continuous / one-shot software force */
#define TI_MCPWM_AQSFRC_PWMA            GENMASK(2, 0)
#define TI_MCPWM_AQSFRC_PWMB            GENMASK(6, 4)
#define TI_MCPWM_AQSFRC_DISABLED        (0)
#define TI_MCPWM_AQSFRC_CONTINUOUS_LOW  (1)
#define TI_MCPWM_AQSFRC_CONTINUOUS_HIGH (2)

/* DBCTL — classical dead-band */
#define TI_MCPWM_DBCTL_OUT_MODE        GENMASK(1, 0)
#define TI_MCPWM_DBCTL_OUT_MODE_BYPASS (0)
#define TI_MCPWM_DBCTL_OUT_MODE_FULL   (3) /* RED on A-path, FED on B-path */
#define TI_MCPWM_DBCTL_POLSEL          GENMASK(3, 2)
#define TI_MCPWM_DBCTL_IN_MODE         GENMASK(5, 4)
#define TI_MCPWM_DBCTL_IN_MODE_PWMA    (0) /* both delays from AQ PWMA */
#define TI_MCPWM_DBCTL_OUTSWAP         GENMASK(7, 6)
#define TI_MCPWM_DBCTL_DEDB_MODE       BIT(8)
#define TI_MCPWM_DBCTL_LOADFEDMODE     GENMASK(17, 16)
#define TI_MCPWM_DBCTL_LOADREDMODE     GENMASK(19, 18)
#define TI_MCPWM_DBCTL_LOAD_ZERO       (0)

/* DBRED / DBFED — 14-bit delay counts in TBCLK ticks */
#define TI_MCPWM_DB_DELAY_MASK GENMASK(13, 0)
#define TI_MCPWM_DB_DELAY_MAX  (BIT(14) - 1U)

/* TZSEL — CBC in [7:0], OST in [23:16] (bit0/16 = TZ1) */
#define TI_MCPWM_TZSEL_CBC_SHIFT 0
#define TI_MCPWM_TZSEL_OST_SHIFT 16
#define TI_MCPWM_TZ_INPUT_MASK   GENMASK(7, 0)

/* TZCTL */
#define TI_MCPWM_TZCTL_TZA      GENMASK(1, 0)
#define TI_MCPWM_TZCTL_TZB      GENMASK(3, 2)
#define TI_MCPWM_TZCTL_CBCPULSE GENMASK(5, 4)

#define TI_MCPWM_TZ_ACTION_HIGH_Z  0
#define TI_MCPWM_TZ_ACTION_HIGH    1
#define TI_MCPWM_TZ_ACTION_LOW     2
#define TI_MCPWM_TZ_ACTION_DISABLE 3

#define TI_MCPWM_TZ_CBC_CLR_NONE        0
#define TI_MCPWM_TZ_CBC_CLR_ZERO        1
#define TI_MCPWM_TZ_CBC_CLR_PERIOD      2
#define TI_MCPWM_TZ_CBC_CLR_ZERO_PERIOD 3

#define TI_MCPWM_INTCLR_CBC BIT(1)
#define TI_MCPWM_INTCLR_OST BIT(2)

#define DEV_CFG(dev)  ((const struct ti_mcpwm_cfg *)(dev)->config)
#define DEV_DATA(dev) ((struct ti_mcpwm_data *)(dev)->data)
#define DEV_REGS(dev) ((struct ti_mcpwm_regs *)DEVICE_MMIO_GET(dev))

struct ti_mcpwm_cfg {
	DEVICE_MMIO_ROM;
	const struct device *clock_dev;
	struct mspm0_sys_clock clock_subsys;
	const struct device *pwren_syscon;
	uint32_t pwren_offset;
	uint8_t pwren_bit;
	const struct device *tbclk_syscon;
	uint32_t tbclk_offset;
	uint8_t tbclk_bit;
	const struct pinctrl_dev_config *pcfg;
	bool db_enable;
	uint8_t db_polsel;
	uint16_t db_red;
	uint16_t db_fed;
	/* ti,clkdiv present: use this fixed TBCLK divider instead of auto-selecting one */
	bool clkdiv_fixed;
	uint8_t clkdiv;
	uint8_t tz_ost_mask;
	uint8_t tz_cbc_mask;
	uint8_t tz_action_a;
	uint8_t tz_action_b;
	uint8_t tz_cbc_clear;
	/* Optional SOCA: enabled only when ti,soca-source is present */
	bool soc_enable;
	uint8_t soc_src;
	uint8_t soc_prescale;
	/* Optional initial CMPC: written only when ti,cmpc is present */
	bool cmpc_set;
	uint16_t cmpc;
	/*
	 * Optional custom action qualifier: enabled when any ti,aq-* is present.
	 * Index order: [0]=ZRO, [1]=PRD, [2]=CAU or CBU, [3]=CAD or CBD.
	 * Values use AQCTL FLD encoding: 0 none, 1 low, 2 high, 3 toggle.
	 */
	bool aq_custom;
	uint8_t aq_a[4];
	uint8_t aq_b[4];
};

struct ti_mcpwm_data {
	DEVICE_MMIO_RAM;
	uint32_t period_cycles[TI_MCPWM_NUM_CHANNELS];
	uint32_t prescale_div;
	uint8_t active_mask;
	bool tbclk_held;
	bool symmetric;
};

/* Global MCPWM TBCLKSYNC gate — shared by every instance */
static atomic_t ti_mcpwm_tbclk_refcount;

static struct ti_mcpwm_pair_regs *ti_mcpwm_pair(struct ti_mcpwm_regs *regs, uint32_t pair)
{
	return (struct ti_mcpwm_pair_regs *)((uint8_t *)regs + TI_MCPWM_PAIR_OFFSET(pair));
}

/*
 * Program the instance-wide dead-band block from DT.
 * Classical template: OUT_MODE=full, IN_MODE=PWMA, no OUTSWAP/DEDB;
 */
static int ti_mcpwm_db_apply(struct ti_mcpwm_regs *regs, const struct ti_mcpwm_cfg *cfg)
{
	uint32_t dbctl;

	if (!cfg->db_enable) {
		regs->DBCTL = FIELD_PREP(TI_MCPWM_DBCTL_OUT_MODE, TI_MCPWM_DBCTL_OUT_MODE_BYPASS);
		return 0;
	}

	if (cfg->db_red > TI_MCPWM_DB_DELAY_MAX || cfg->db_fed > TI_MCPWM_DB_DELAY_MAX) {
		LOG_ERR("deadband delay exceeds 14-bit max (%u)",
			(unsigned int)TI_MCPWM_DB_DELAY_MAX);
		return -EINVAL;
	}

	regs->DBRED = cfg->db_red & TI_MCPWM_DB_DELAY_MASK;
	regs->DBREDS = cfg->db_red & TI_MCPWM_DB_DELAY_MASK;
	regs->DBFED = cfg->db_fed & TI_MCPWM_DB_DELAY_MASK;
	regs->DBFEDS = cfg->db_fed & TI_MCPWM_DB_DELAY_MASK;

	dbctl = FIELD_PREP(TI_MCPWM_DBCTL_OUT_MODE, TI_MCPWM_DBCTL_OUT_MODE_FULL) |
		FIELD_PREP(TI_MCPWM_DBCTL_POLSEL, cfg->db_polsel) |
		FIELD_PREP(TI_MCPWM_DBCTL_IN_MODE, TI_MCPWM_DBCTL_IN_MODE_PWMA) |
		FIELD_PREP(TI_MCPWM_DBCTL_OUTSWAP, 0) |
		FIELD_PREP(TI_MCPWM_DBCTL_LOADFEDMODE, TI_MCPWM_DBCTL_LOAD_ZERO) |
		FIELD_PREP(TI_MCPWM_DBCTL_LOADREDMODE, TI_MCPWM_DBCTL_LOAD_ZERO);
	/* DEDB_MODE left clear — normal dual-path dead-band */

	regs->DBCTL = dbctl;
	return 0;
}

/*
 * Program instance-wide trip-zone from DT. Omit masks → TZSEL=0 (bypass).
 * TZA/TZB apply to every A/B channel on this MCPWM instance.
 */
static int ti_mcpwm_tz_apply(struct ti_mcpwm_regs *regs, const struct ti_mcpwm_cfg *cfg)
{
	uint32_t tzsel;
	uint32_t tzctl;
	uint8_t ost = cfg->tz_ost_mask & TI_MCPWM_TZ_INPUT_MASK;
	uint8_t cbc = cfg->tz_cbc_mask & TI_MCPWM_TZ_INPUT_MASK;

	if (ost == 0U && cbc == 0U) {
		regs->TZSEL = 0U;
		return 0;
	}

	if (cfg->tz_action_a > TI_MCPWM_TZ_ACTION_DISABLE ||
	    cfg->tz_action_b > TI_MCPWM_TZ_ACTION_DISABLE ||
	    cfg->tz_cbc_clear > TI_MCPWM_TZ_CBC_CLR_ZERO_PERIOD) {
		LOG_ERR("invalid trip-zone action/clear encoding");
		return -EINVAL;
	}

	tzsel = ((uint32_t)cbc << TI_MCPWM_TZSEL_CBC_SHIFT) |
		((uint32_t)ost << TI_MCPWM_TZSEL_OST_SHIFT);
	tzctl = FIELD_PREP(TI_MCPWM_TZCTL_TZA, cfg->tz_action_a) |
		FIELD_PREP(TI_MCPWM_TZCTL_TZB, cfg->tz_action_b) |
		FIELD_PREP(TI_MCPWM_TZCTL_CBCPULSE, cfg->tz_cbc_clear);

	regs->TZCTL = tzctl;
	regs->TZSEL = tzsel;

	return 0;
}

static int ti_mcpwm_pwren_enable(const struct ti_mcpwm_cfg *cfg)
{
	uint32_t mask;
	uint32_t rst;
	int ret;

	if (!device_is_ready(cfg->pwren_syscon)) {
		LOG_ERR("SYSCTL (pwren) device not ready");
		return -ENODEV;
	}

	/*
	 * Reset the MCPWM instance before enabling power so leftover
	 * trip-zone / force / deadband state cannot leave the outputs
	 * in high-Z (looks like floating noise on a LA).
	 */
	rst = BIT(cfg->pwren_bit) | TI_MCPWM_SYSCTL_RSTCTL_KEY;
	ret = syscon_write_reg(cfg->pwren_syscon, MSPM_SYSCTL_RSTCTL_CLEAR_MCPERIPH, rst);
	if (ret < 0) {
		LOG_ERR("failed to clear MCPWM reset sticky: %d", ret);
		return ret;
	}
	ret = syscon_write_reg(cfg->pwren_syscon, MSPM_SYSCTL_RSTCTL_ASSERT_MCPERIPH, rst);
	if (ret < 0) {
		LOG_ERR("failed to assert MCPWM reset: %d", ret);
		return ret;
	}

	mask = BIT(cfg->pwren_bit) | TI_MCPWM_SYSCTL_PWREN_KEY;
	ret = syscon_update_bits(cfg->pwren_syscon, cfg->pwren_offset, mask, mask);
	if (ret < 0) {
		LOG_ERR("failed to set SYSCTL PWREN bit %u: %d", cfg->pwren_bit, ret);
		return ret;
	}

	msp_delay_peripheral_startup();

	return 0;
}

static int ti_mcpwm_tbclk_acquire(const struct ti_mcpwm_cfg *cfg)
{
	uint32_t tbclk_reg;
	int err;

	if (atomic_inc(&ti_mcpwm_tbclk_refcount) != 0) {
		return 0;
	}

	if (!device_is_ready(cfg->tbclk_syscon)) {
		LOG_ERR("SYSCTL (tbclk) device not ready");
		atomic_dec(&ti_mcpwm_tbclk_refcount);
		return -ENODEV;
	}

	err = syscon_read_reg(cfg->tbclk_syscon, cfg->tbclk_offset, &tbclk_reg);
	if (err != 0) {
		LOG_ERR("failed to read TBCLKSYNC register");
		atomic_dec(&ti_mcpwm_tbclk_refcount);
		return err;
	}

	tbclk_reg |= BIT(cfg->tbclk_bit);
	err = syscon_write_reg(cfg->tbclk_syscon, cfg->tbclk_offset, tbclk_reg);
	if (err != 0) {
		LOG_ERR("failed to set TBCLKSYNC");
		atomic_dec(&ti_mcpwm_tbclk_refcount);
		return err;
	}

	return 0;
}

static int ti_mcpwm_tbclk_release(const struct ti_mcpwm_cfg *cfg)
{
	uint32_t tbclk_reg;
	int err;

	if (atomic_dec(&ti_mcpwm_tbclk_refcount) != 1) {
		return 0;
	}

	err = syscon_read_reg(cfg->tbclk_syscon, cfg->tbclk_offset, &tbclk_reg);
	if (err != 0) {
		LOG_ERR("failed to read TBCLKSYNC register");
		return err;
	}

	tbclk_reg &= ~BIT(cfg->tbclk_bit);
	err = syscon_write_reg(cfg->tbclk_syscon, cfg->tbclk_offset, tbclk_reg);
	if (err != 0) {
		LOG_ERR("failed to clear TBCLKSYNC");
		return err;
	}

	return 0;
}

static void ti_mcpwm_pair_aq_force(struct ti_mcpwm_pair_regs *pair, bool is_b, uint32_t force)
{
	uint32_t aqsfrc = pair->AQSFRC;

	if (is_b) {
		aqsfrc &= ~TI_MCPWM_AQSFRC_PWMB;
		aqsfrc |= FIELD_PREP(TI_MCPWM_AQSFRC_PWMB, force);
	} else {
		aqsfrc &= ~TI_MCPWM_AQSFRC_PWMA;
		aqsfrc |= FIELD_PREP(TI_MCPWM_AQSFRC_PWMA, force);
	}

	pair->AQSFRC = aqsfrc;
}

/* Timing resolved for one request. Computed fully before any register is written. */
struct ti_mcpwm_timing {
	uint8_t clkdiv;
	uint32_t prescale_div;
	uint32_t tb_period;
	uint32_t tb_pulse;
};

/*
 * Resolve TBCLK divider and TBPRD/CMP counts. Pure function: no register writes,
 * so a rejected request leaves the hardware exactly as it was.
 *
 * Divider is the DT value. Period and pulse round down to whole
 * TBCLK ticks. A period that does not fit TBPRD at this divider returns -EINVAL.
 *
 * Auto: smallest divider such that the period fits TBPRD; counts round down.
 */
static int ti_mcpwm_compute_timing(const struct ti_mcpwm_cfg *cfg, bool symmetric,
				   uint32_t period_cycles, uint32_t pulse_cycles,
				   struct ti_mcpwm_timing *t)
{
	uint32_t sym_div = symmetric ? 2U : 1U;
	uint32_t quantum;

	if (cfg->clkdiv_fixed) {
		quantum = BIT(cfg->clkdiv) * sym_div;

		if ((period_cycles / quantum) > TI_MCPWM_PERIOD_CYCLES_MAX) {
			LOG_ERR("period %u does not fit TBPRD with fixed clkdiv %u", period_cycles,
				cfg->clkdiv);
			return -EINVAL;
		}

		t->clkdiv = cfg->clkdiv;
	} else {
		uint8_t clkdiv;

		for (clkdiv = 0; clkdiv <= TI_MCPWM_TBCTL_CLKDIV_MAX; clkdiv++) {
			if (period_cycles <= (uint32_t)TI_MCPWM_PERIOD_CYCLES_MAX * BIT(clkdiv)) {
				break;
			}
		}

		if (clkdiv > TI_MCPWM_TBCTL_CLKDIV_MAX) {
			LOG_ERR("period %u does not fit TBPRD for any clkdiv", period_cycles);
			return -EINVAL;
		}

		t->clkdiv = clkdiv;
	}

	t->prescale_div = BIT(t->clkdiv);
	t->tb_period = period_cycles / (t->prescale_div * sym_div);
	t->tb_pulse = pulse_cycles / (t->prescale_div * sym_div);

	if (t->tb_period == 0U) {
		LOG_ERR("period %u is too short for TBCLK", period_cycles);
		return -EINVAL;
	}

	return 0;
}

/* Write TBCTL only; called after ti_mcpwm_compute_timing() has accepted the request */
static void ti_mcpwm_write_tbctl(struct ti_mcpwm_regs *regs, bool symmetric, uint8_t clkdiv)
{
	uint32_t tbctl = regs->TBCTL;

	/* shadow load TBPRDS → TBPRD on CTR = 0 */
	tbctl &= ~TI_MCPWM_TBCTL_PRDLD;

	/* Free-run under debugger */
	tbctl &= ~TI_MCPWM_TBCTL_FREE_SOFT;
	tbctl |= FIELD_PREP(TI_MCPWM_TBCTL_FREE_SOFT, TI_MCPWM_TBCTL_FREE_SOFT_RUN);

	tbctl &= ~TI_MCPWM_TBCTL_CTRMODE;
	if (symmetric) {
		tbctl |= FIELD_PREP(TI_MCPWM_TBCTL_CTRMODE, TI_MCPWM_TBCTL_CTRMODE_UP_DOWN);
	} else {
		tbctl |= FIELD_PREP(TI_MCPWM_TBCTL_CTRMODE, TI_MCPWM_TBCTL_CTRMODE_UP);
	}

	tbctl &= ~TI_MCPWM_TBCTL_CLKDIV;
	tbctl |= FIELD_PREP(TI_MCPWM_TBCTL_CLKDIV, clkdiv);

	regs->TBCTL = tbctl;
}

static void ti_mcpwm_configure_aq(struct ti_mcpwm_pair_regs *pair, bool is_b, bool symmetric,
				  bool polarity)
{
	uint32_t upmask = is_b ? TI_MCPWM_AQCTL_CBU : TI_MCPWM_AQCTL_CAU;
	uint32_t downmask = is_b ? TI_MCPWM_AQCTL_CBD : TI_MCPWM_AQCTL_CAD;
	uint32_t aqctl = is_b ? pair->AQCTLB : pair->AQCTLA;

	aqctl &= ~(TI_MCPWM_AQCTL_ZRO | TI_MCPWM_AQCTL_PRD | upmask | downmask);

	if (polarity == PWM_POLARITY_NORMAL) {
		aqctl |= FIELD_PREP(upmask, TI_MCPWM_AQCTL_FLD_CLR);
		aqctl &= ~TI_MCPWM_AQCTL_PRD;

		if (symmetric) {
			aqctl &= ~TI_MCPWM_AQCTL_ZRO;
			aqctl |= FIELD_PREP(downmask, TI_MCPWM_AQCTL_FLD_SET);
		} else {
			aqctl |= FIELD_PREP(TI_MCPWM_AQCTL_ZRO, TI_MCPWM_AQCTL_FLD_SET);
			aqctl &= ~downmask;
		}
	} else {
		aqctl |= FIELD_PREP(upmask, TI_MCPWM_AQCTL_FLD_SET);
		aqctl &= ~TI_MCPWM_AQCTL_ZRO;

		if (symmetric) {
			aqctl &= ~TI_MCPWM_AQCTL_PRD;
			aqctl |= FIELD_PREP(downmask, TI_MCPWM_AQCTL_FLD_CLR);
		} else {
			aqctl |= FIELD_PREP(TI_MCPWM_AQCTL_PRD, TI_MCPWM_AQCTL_FLD_CLR);
			aqctl &= ~downmask;
		}
	}

	if (is_b) {
		pair->AQCTLB = aqctl;
		pair->AQCTLBS = aqctl;
	} else {
		pair->AQCTLA = aqctl;
		pair->AQCTLAS = aqctl;
	}
}

/*
 * Custom AQ from DT: replaces the polarity/symmetric defaults for this output.
 * Only called when cfg->aq_custom is set; the default path is unchanged otherwise.
 */
static void ti_mcpwm_apply_custom_aq(struct ti_mcpwm_pair_regs *pair, bool is_b,
				     const struct ti_mcpwm_cfg *cfg)
{
	const uint8_t *v = is_b ? cfg->aq_b : cfg->aq_a;
	uint32_t aqctl = is_b ? pair->AQCTLB : pair->AQCTLA;

	aqctl &= ~(TI_MCPWM_AQCTL_ZRO | TI_MCPWM_AQCTL_PRD |
		   (is_b ? TI_MCPWM_AQCTL_CBU : TI_MCPWM_AQCTL_CAU) |
		   (is_b ? TI_MCPWM_AQCTL_CBD : TI_MCPWM_AQCTL_CAD));

	aqctl |= FIELD_PREP(TI_MCPWM_AQCTL_ZRO, v[0]);
	aqctl |= FIELD_PREP(TI_MCPWM_AQCTL_PRD, v[1]);
	aqctl |= FIELD_PREP(is_b ? TI_MCPWM_AQCTL_CBU : TI_MCPWM_AQCTL_CAU, v[2]);
	aqctl |= FIELD_PREP(is_b ? TI_MCPWM_AQCTL_CBD : TI_MCPWM_AQCTL_CAD, v[3]);

	if (is_b) {
		pair->AQCTLB = aqctl;
		pair->AQCTLBS = aqctl;
	} else {
		pair->AQCTLA = aqctl;
		pair->AQCTLAS = aqctl;
	}
}

static int ti_mcpwm_enable_channel(const struct device *dev, uint32_t channel)
{
	struct ti_mcpwm_data *data = DEV_DATA(dev);
	struct ti_mcpwm_regs *regs = DEV_REGS(dev);
	struct ti_mcpwm_pair_regs *pair = ti_mcpwm_pair(regs, channel / 2U);
	bool is_b = (channel % 2U) != 0U;
	int err;

	/* Start the clock first; release the output from force only after it is running */
	if (!data->tbclk_held) {
		err = ti_mcpwm_tbclk_acquire(DEV_CFG(dev));
		if (err != 0) {
			return err;
		}
		data->tbclk_held = true;
	}

	ti_mcpwm_pair_aq_force(pair, is_b, TI_MCPWM_AQSFRC_DISABLED);
	data->active_mask |= BIT(channel);

	return 0;
}

static int ti_mcpwm_disable_channel(const struct device *dev, uint32_t channel)
{
	struct ti_mcpwm_data *data = DEV_DATA(dev);
	struct ti_mcpwm_regs *regs = DEV_REGS(dev);
	struct ti_mcpwm_pair_regs *pair = ti_mcpwm_pair(regs, channel / 2U);
	bool is_b = (channel % 2U) != 0U;
	int err = 0;

	ti_mcpwm_pair_aq_force(pair, is_b, TI_MCPWM_AQSFRC_CONTINUOUS_LOW);

	data->period_cycles[channel] = 0;
	data->active_mask &= ~BIT(channel);

	if (data->active_mask != 0U || !data->tbclk_held) {
		return 0;
	}

	err = ti_mcpwm_tbclk_release(DEV_CFG(dev));
	if (err == 0) {
		data->tbclk_held = false;
	}

	return err;
}

static int ti_mcpwm_set_cycles(const struct device *dev, uint32_t channel, uint32_t period_cycles,
			       uint32_t pulse_cycles, pwm_flags_t flags)
{
	const struct ti_mcpwm_cfg *cfg = DEV_CFG(dev);
	struct ti_mcpwm_regs *regs = DEV_REGS(dev);
	struct ti_mcpwm_data *data = DEV_DATA(dev);
	struct ti_mcpwm_pair_regs *pair;
	struct ti_mcpwm_timing timing;
	bool is_b;
	int err;

	if (channel >= TI_MCPWM_NUM_CHANNELS) {
		LOG_ERR("invalid channel number %u", channel);
		return -EINVAL;
	}

	for (uint32_t i = 0; i < TI_MCPWM_NUM_CHANNELS; i++) {
		if (i != channel && data->period_cycles[i] != 0U &&
		    data->period_cycles[i] != period_cycles) {
			LOG_ERR("period value must be same as other channels");
			return -EINVAL;
		}
	}

	if (period_cycles == 0U) {
		err = ti_mcpwm_disable_channel(dev, channel);
		if (err != 0) {
			LOG_ERR("failed to disable MCPWM channel %u", channel);
			return err;
		}
		return 0;
	}

	if (pulse_cycles > period_cycles) {
		pulse_cycles = period_cycles;
	}

	/* Validate and resolve all timing first: a rejected request writes no registers */
	err = ti_mcpwm_compute_timing(cfg, data->symmetric, period_cycles, pulse_cycles, &timing);
	if (err != 0) {
		return err;
	}

	pair = ti_mcpwm_pair(regs, channel / 2U);
	is_b = (channel % 2U) != 0U;

	/* Program AQ, TB, CMP while TBCLK may still be gated */
	if (cfg->aq_custom) {
		ti_mcpwm_apply_custom_aq(pair, is_b, cfg);
	} else {
		ti_mcpwm_configure_aq(pair, is_b, data->symmetric, flags & PWM_POLARITY_MASK);
	}
	ti_mcpwm_write_tbctl(regs, data->symmetric, timing.clkdiv);
	data->prescale_div = timing.prescale_div;

	/* active + shadow so the first cycle is correct and later loads stay in sync */
	regs->TBPRD = timing.tb_period;
	regs->TBPRDS = timing.tb_period;

	if (is_b) {
		pair->CMPB = timing.tb_pulse;
		pair->CMPBS = timing.tb_pulse;
	} else {
		pair->CMPA = timing.tb_pulse;
		pair->CMPAS = timing.tb_pulse;
	}

	err = ti_mcpwm_enable_channel(dev, channel);
	if (err != 0) {
		return err;
	}

	data->period_cycles[channel] = period_cycles;
	return 0;
}

static int ti_mcpwm_get_cycles_per_sec(const struct device *dev, uint32_t channel, uint64_t *cycles)
{
	const struct ti_mcpwm_cfg *cfg = DEV_CFG(dev);
	struct mspm0_sys_clock clock_subsys = cfg->clock_subsys;
	uint32_t rate;
	int ret;

	ARG_UNUSED(channel);

	if (cycles == NULL) {
		return -EINVAL;
	}

	ret = clock_control_get_rate(cfg->clock_dev, (clock_control_subsys_t)&clock_subsys, &rate);
	if (ret < 0) {
		return ret;
	}

	*cycles = rate;
	return 0;
}

static int ti_mcpwm_init(const struct device *dev)
{
	const struct ti_mcpwm_cfg *cfg = DEV_CFG(dev);
	struct ti_mcpwm_regs *regs;
	int ret;

	ret = ti_mcpwm_pwren_enable(cfg);
	if (ret < 0) {
		return ret;
	}

	DEVICE_MMIO_MAP(dev, K_MEM_CACHE_NONE);
	regs = DEV_REGS(dev);

	/* Shadow → active on CTR = 0 for all compares and AQ actions */
	regs->CMPCTL = FIELD_PREP(TI_MCPWM_CMPCTL_PWM1_LOADAMODE, TI_MCPWM_CMPCTL_LOAD_ZERO) |
		       FIELD_PREP(TI_MCPWM_CMPCTL_PWM1_LOADBMODE, TI_MCPWM_CMPCTL_LOAD_ZERO) |
		       FIELD_PREP(TI_MCPWM_CMPCTL_PWM2_LOADAMODE, TI_MCPWM_CMPCTL_LOAD_ZERO) |
		       FIELD_PREP(TI_MCPWM_CMPCTL_PWM2_LOADBMODE, TI_MCPWM_CMPCTL_LOAD_ZERO) |
		       FIELD_PREP(TI_MCPWM_CMPCTL_PWM3_LOADAMODE, TI_MCPWM_CMPCTL_LOAD_ZERO) |
		       FIELD_PREP(TI_MCPWM_CMPCTL_PWM3_LOADBMODE, TI_MCPWM_CMPCTL_LOAD_ZERO);

	regs->AQCTL = FIELD_PREP(TI_MCPWM_AQCTL_PWM1_LDAQAMODE, TI_MCPWM_AQCTL_LOAD_ZERO) |
		      FIELD_PREP(TI_MCPWM_AQCTL_PWM1_LDAQBMODE, TI_MCPWM_AQCTL_LOAD_ZERO) |
		      FIELD_PREP(TI_MCPWM_AQCTL_PWM2_LDAQAMODE, TI_MCPWM_AQCTL_LOAD_ZERO) |
		      FIELD_PREP(TI_MCPWM_AQCTL_PWM2_LDAQBMODE, TI_MCPWM_AQCTL_LOAD_ZERO) |
		      FIELD_PREP(TI_MCPWM_AQCTL_PWM3_LDAQAMODE, TI_MCPWM_AQCTL_LOAD_ZERO) |
		      FIELD_PREP(TI_MCPWM_AQCTL_PWM3_LDAQBMODE, TI_MCPWM_AQCTL_LOAD_ZERO);

	ret = ti_mcpwm_db_apply(regs, cfg);
	if (ret < 0) {
		return ret;
	}

	ret = ti_mcpwm_tz_apply(regs, cfg);
	if (ret < 0) {
		return ret;
	}

	/* Optional SOCA: only touches SOC registers when ti,soca-source is present */
	if (cfg->soc_enable) {
		uint32_t socsel = regs->SOCSEL & ~TI_MCPWM_SOC_SRC_MASK;
		uint32_t socper = regs->SOCPERIOD & ~TI_MCPWM_SOC_PERIOD_MASK;

		regs->SOCSEL = socsel | ((uint32_t)cfg->soc_src & TI_MCPWM_SOC_SRC_MASK);
		regs->SOCPERIOD = socper | ((uint32_t)cfg->soc_prescale & TI_MCPWM_SOC_PERIOD_MASK);
		regs->SOCEN |= BIT(0);
	}

	/* Optional initial CMPC: only written when ti,cmpc is present */
	if (cfg->cmpc_set) {
		regs->CMPCS = cfg->cmpc;
		regs->CMPC = cfg->cmpc;
	}

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("failed to configure pinctrl: %d", ret);
		return ret;
	}

	return 0;
}

static DEVICE_API(pwm, ti_mcpwm_api) = {
	.set_cycles = ti_mcpwm_set_cycles,
	.get_cycles_per_sec = ti_mcpwm_get_cycles_per_sec,
};

static bool ti_mcpwm_is_dev(const struct device *dev)
{
	return (dev != NULL) && (dev->api == &ti_mcpwm_api);
}

uint32_t ti_mcpwm_tz_flag_get(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return 0U;
	}

	regs = DEV_REGS(dev);
	return regs->TZCBCOSTFLAG & TI_MCPWM_TZ_FLAG_ALL;
}

int ti_mcpwm_tz_flag_clear(const struct device *dev, uint32_t flags)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->TZCBCOSTCLR = flags & TI_MCPWM_TZ_FLAG_ALL;
	return 0;
}

int ti_mcpwm_tz_ost_clear(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->INTCLR = TI_MCPWM_INTCLR_OST;
	regs->TZCBCOSTCLR = TI_MCPWM_TZ_FLAG_OST_ALL;
	return 0;
}

int ti_mcpwm_tz_cbc_int_clear(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->INTCLR = TI_MCPWM_INTCLR_CBC;
	return 0;
}

int ti_mcpwm_tz_sources_set(const struct device *dev, uint8_t ost_mask, uint8_t cbc_mask)
{
	struct ti_mcpwm_regs *regs;
	uint8_t ost = ost_mask & TI_MCPWM_TZ_INPUT_MASK;
	uint8_t cbc = cbc_mask & TI_MCPWM_TZ_INPUT_MASK;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->TZSEL = ((uint32_t)cbc << TI_MCPWM_TZSEL_CBC_SHIFT) |
		      ((uint32_t)ost << TI_MCPWM_TZSEL_OST_SHIFT);
	return 0;
}

int ti_mcpwm_soc_config(const struct device *dev, uint8_t soc, uint8_t src, uint8_t prescale,
			bool en)
{
	struct ti_mcpwm_regs *regs;
	uint32_t socsel;
	uint32_t socper;
	uint32_t socen;
	uint32_t shift;

	if (!ti_mcpwm_is_dev(dev) || soc >= TI_MCPWM_SOC_COUNT || src > TI_MCPWM_SOC_SRC_MASK ||
	    prescale < 1U || prescale > TI_MCPWM_SOC_PERIOD_MASK) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	shift = TI_MCPWM_SOC_FIELD_SHIFT(soc);

	socsel = regs->SOCSEL;
	socsel &= ~(TI_MCPWM_SOC_SRC_MASK << shift);
	socsel |= ((uint32_t)src & TI_MCPWM_SOC_SRC_MASK) << shift;
	regs->SOCSEL = socsel;

	socper = regs->SOCPERIOD;
	socper &= ~(TI_MCPWM_SOC_PERIOD_MASK << shift);
	socper |= ((uint32_t)prescale & TI_MCPWM_SOC_PERIOD_MASK) << shift;
	regs->SOCPERIOD = socper;

	socen = regs->SOCEN;
	if (en) {
		socen |= BIT(soc);
	} else {
		socen &= ~BIT(soc);
	}
	regs->SOCEN = socen;

	return 0;
}

int ti_mcpwm_set_cmpc(const struct device *dev, uint16_t v)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->CMPCS = v;
	regs->CMPC = v;
	return 0;
}

int ti_mcpwm_set_cmp_3ph(const struct device *dev, uint16_t u, uint16_t v, uint16_t w)
{
	struct ti_mcpwm_regs *regs;
	struct ti_mcpwm_pair_regs *pair;
	const uint16_t phase[TI_MCPWM_NUM_PAIRS] = {u, v, w};

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	for (uint32_t i = 0; i < TI_MCPWM_NUM_PAIRS; i++) {
		pair = ti_mcpwm_pair(regs, i);
		pair->CMPAS = phase[i];
		pair->CMPBS = phase[i];
		pair->CMPA = phase[i];
		pair->CMPB = phase[i];
	}
	return 0;
}

int ti_mcpwm_aq_force(const struct device *dev, enum ti_mcpwm_aq_force mode)
{
	struct ti_mcpwm_regs *regs;
	struct ti_mcpwm_pair_regs *pair;
	uint32_t force;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	switch (mode) {
	case TI_MCPWM_AQ_FORCE_RELEASE:
		force = TI_MCPWM_AQSFRC_DISABLED;
		break;
	case TI_MCPWM_AQ_FORCE_LOW:
	case TI_MCPWM_AQ_FORCE_BRAKE:
		force = TI_MCPWM_AQSFRC_CONTINUOUS_LOW;
		break;
	default:
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	for (uint32_t i = 0; i < TI_MCPWM_NUM_PAIRS; i++) {
		pair = ti_mcpwm_pair(regs, i);
		ti_mcpwm_pair_aq_force(pair, false, force);
		ti_mcpwm_pair_aq_force(pair, true, force);
	}
	return 0;
}

int ti_mcpwm_db_enable(const struct device *dev, bool en)
{
	struct ti_mcpwm_regs *regs;
	uint32_t dbctl;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	dbctl = regs->DBCTL;
	dbctl &= ~TI_MCPWM_DBCTL_OUT_MODE;
	dbctl |= FIELD_PREP(TI_MCPWM_DBCTL_OUT_MODE,
			    en ? TI_MCPWM_DBCTL_OUT_MODE_FULL : TI_MCPWM_DBCTL_OUT_MODE_BYPASS);
	regs->DBCTL = dbctl;
	return 0;
}

int ti_mcpwm_tb_stop(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->TBCTL = (regs->TBCTL & ~TI_MCPWM_TBCTL_CTRMODE) |
		      FIELD_PREP(TI_MCPWM_TBCTL_CTRMODE, TI_MCPWM_TBCTL_CTRMODE_STOP);
	return 0;
}

int ti_mcpwm_tb_run(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;
	struct ti_mcpwm_data *data;
	uint32_t mode;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	data = DEV_DATA(dev);

	/* The time base counter only advances when TBCLKSYNC is set. Acquire it here, not only
	 * when a channel output is enabled, so a time base started without outputs (e.g. the
	 * FOC offset-calibration stage that needs SOCA/ADC) still runs. Shares tbclk_held with
	 * enable/disable_channel so the refcount stays balanced. */
	if (!data->tbclk_held) {
		int err = ti_mcpwm_tbclk_acquire(DEV_CFG(dev));

		if (err != 0) {
			return err;
		}
		data->tbclk_held = true;
	}

	mode = data->symmetric ? TI_MCPWM_TBCTL_CTRMODE_UP_DOWN : TI_MCPWM_TBCTL_CTRMODE_UP;
	regs->TBCTL = (regs->TBCTL & ~TI_MCPWM_TBCTL_CTRMODE) | FIELD_PREP(TI_MCPWM_TBCTL_CTRMODE, mode);
	return 0;
}

int ti_mcpwm_set_period(const struct device *dev, uint16_t tbprd)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev) || tbprd == 0U) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->TBPRD = tbprd;
	regs->TBPRDS = tbprd;
	return 0;
}

int ti_mcpwm_tz_ost_int_clear(const struct device *dev)
{
	struct ti_mcpwm_regs *regs;

	if (!ti_mcpwm_is_dev(dev)) {
		return -EINVAL;
	}

	regs = DEV_REGS(dev);
	regs->INTCLR = TI_MCPWM_INTCLR_OST;
	return 0;
}

#define TI_MCPWM_DB_POLSEL(n)                                                                    \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ti_deadband_mode),                                    \
		    (DT_INST_ENUM_IDX(n, ti_deadband_mode)), (0))

#define TI_MCPWM_TZ_ACTION_A(n)                                                                    \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ti_tz_action_a),                                      \
		    (DT_INST_ENUM_IDX(n, ti_tz_action_a)), (TI_MCPWM_TZ_ACTION_DISABLE))

#define TI_MCPWM_TZ_ACTION_B(n)                                                                    \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ti_tz_action_b),                                      \
		    (DT_INST_ENUM_IDX(n, ti_tz_action_b)), (TI_MCPWM_TZ_ACTION_DISABLE))

#define TI_MCPWM_TZ_CBC_CLEAR(n)                                                                   \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(n, ti_tz_cbc_clear),                                     \
		    (DT_INST_ENUM_IDX(n, ti_tz_cbc_clear)), (TI_MCPWM_TZ_CBC_CLR_NONE))

/* Optional custom AQ: enum index (none=0, low=1, high=2, toggle=3) or default */
#define TI_MCPWM_AQ_ENUM(n, prop, def) DT_INST_ENUM_IDX_OR(n, prop, def)
#define TI_MCPWM_AQ_ANY(n)                                                                         \
	(DT_INST_NODE_HAS_PROP(n, ti_aq_zro) || DT_INST_NODE_HAS_PROP(n, ti_aq_prd) ||             \
	 DT_INST_NODE_HAS_PROP(n, ti_aq_cau) || DT_INST_NODE_HAS_PROP(n, ti_aq_cad) ||             \
	 DT_INST_NODE_HAS_PROP(n, ti_aq_cbu) || DT_INST_NODE_HAS_PROP(n, ti_aq_cbd))

#define TI_MCPWM_INIT(n)                                                                         \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const struct ti_mcpwm_cfg ti_mcpwm_config_##n = {                                   \
		DEVICE_MMIO_ROM_INIT(DT_DRV_INST(n)),                                              \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = MSPM0_CLOCK_SUBSYS_FN(n),                                          \
		.pwren_syscon = DEVICE_DT_GET(DT_INST_PHANDLE(n, ti_pwren)),                       \
		.pwren_offset = DT_INST_PHA(n, ti_pwren, offset),                                  \
		.pwren_bit = DT_INST_PHA(n, ti_pwren, bit),                                        \
		.tbclk_syscon = DEVICE_DT_GET(DT_INST_PHANDLE(n, ti_tbclk)),                       \
		.tbclk_offset = DT_INST_PHA(n, ti_tbclk, offset),                                  \
		.tbclk_bit = DT_INST_PHA(n, ti_tbclk, bit),                                        \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.db_enable = DT_INST_NODE_HAS_PROP(n, ti_deadband_mode),                           \
		.db_polsel = TI_MCPWM_DB_POLSEL(n),                                                \
		.db_red = DT_INST_PROP_OR(n, ti_deadband_red, 0),                                  \
		.db_fed = DT_INST_PROP_OR(n, ti_deadband_fed, 0),                                  \
		.clkdiv_fixed = DT_INST_NODE_HAS_PROP(n, ti_clkdiv),                               \
		.clkdiv = DT_INST_PROP_OR(n, ti_clkdiv, 0),                                        \
		.tz_ost_mask = DT_INST_PROP_OR(n, ti_tz_ost_mask, 0),                              \
		.tz_cbc_mask = DT_INST_PROP_OR(n, ti_tz_cbc_mask, 0),                              \
		.tz_action_a = TI_MCPWM_TZ_ACTION_A(n),                                            \
		.tz_action_b = TI_MCPWM_TZ_ACTION_B(n),                                            \
		.tz_cbc_clear = TI_MCPWM_TZ_CBC_CLEAR(n),                                          \
		.soc_enable = DT_INST_NODE_HAS_PROP(n, ti_soca_source),                            \
		.soc_src = DT_INST_PROP_OR(n, ti_soca_source, 0),                                  \
		.soc_prescale = DT_INST_PROP_OR(n, ti_soca_prescale, 1),                           \
		.cmpc_set = DT_INST_NODE_HAS_PROP(n, ti_cmpc),                                     \
		.cmpc = DT_INST_PROP_OR(n, ti_cmpc, 0),                                            \
		.aq_custom = TI_MCPWM_AQ_ANY(n),                                                   \
		.aq_a = {TI_MCPWM_AQ_ENUM(n, ti_aq_zro, 0), TI_MCPWM_AQ_ENUM(n, ti_aq_prd, 0),   \
			 TI_MCPWM_AQ_ENUM(n, ti_aq_cau, 0), TI_MCPWM_AQ_ENUM(n, ti_aq_cad, 0)},   \
		.aq_b = {TI_MCPWM_AQ_ENUM(n, ti_aq_zro, 0), TI_MCPWM_AQ_ENUM(n, ti_aq_prd, 0),   \
			 TI_MCPWM_AQ_ENUM(n, ti_aq_cbu, 0), TI_MCPWM_AQ_ENUM(n, ti_aq_cbd, 0)},   \
	};                                                                                      \
                                                                                                   \
	static struct ti_mcpwm_data ti_mcpwm_data_##n = {                                          \
		.symmetric = DT_INST_PROP(n, symmetric),                                           \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, ti_mcpwm_init, NULL, &ti_mcpwm_data_##n, &ti_mcpwm_config_##n,    \
			      POST_KERNEL, CONFIG_PWM_INIT_PRIORITY, &ti_mcpwm_api);

DT_INST_FOREACH_STATUS_OKAY(TI_MCPWM_INIT)
