/*
 * SPDX-FileCopyrightText: 2026 Texas Instruments Incorporated
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT ti_mspm33_hsadc

#include <errno.h>

#define LOG_LEVEL CONFIG_ADC_LOG_LEVEL
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(adc_mspm33_hsadc);

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/dt-bindings/clock/mspm0_clock.h>
#include <zephyr/drivers/clock_control/mspm0_clock_control.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>
#include <zephyr/drivers/adc/adc_mspm33_hsadc.h>
#include <soc.h>

#include <stddef.h>

#define ADC_CONTEXT_USES_KERNEL_TIMER
#include "adc_context.h"

#define HSADC_RESOLUTION       12
#define HSADC_MAX_SOCS         16
#define HSADC_MAX_SEQS         4
#define HSADC_MAX_OVERSAMPLING 3
#define HSADC_CHANNEL_MAX      32
#define HSADC_MIN_ACQ_CYCLES   1U
#define HSADC_MAX_ACQ_CYCLES   1472U
#define HSADC_DEFAULT_ACQ_NS   1000U
#define HSADC_NS_PER_SEC       1000000000ULL
#define HSADC_POWERUP_DELAY_US 500

/* Reference voltage selection owned by the instance */
#define HSADC_REF_NONE     0
#define HSADC_REF_INTERNAL 1
#define HSADC_REF_EXTERNAL 2

/* gprcm.pwren bits */
#define HSADC_PWREN_ENABLE         BIT(0)
#define HSADC_PWREN_KEY            GENMASK(31, 24)
#define HSADC_PWREN_KEY_VAL_UNLOCK 0x26U

/* gprcm.rstctl bits */
#define HSADC_RSTCTL_RESETASSERT    BIT(0)
#define HSADC_RSTCTL_RESETSTKYCLR   BIT(1)
#define HSADC_RSTCTL_KEY            GENMASK(31, 24)
#define HSADC_RSTCTL_KEY_VAL_UNLOCK 0xB1U

/* adcctl1 bits */
#define HSADC_ADCCTL1_INTPULSEPOS BIT(2)
#define HSADC_ADCCTL1_ADCPWDNZ    BIT(7)

/* adcctl2 bits */
#define HSADC_ADCCTL2_PRESCALE GENMASK(3, 0)

/* adcintsel bits (INT1) */
#define HSADC_ADCINTSEL_INT1SEL GENMASK(3, 0)
#define HSADC_ADCINTSEL_INT1CONT BIT(6)
#define HSADC_ADCINTSEL_INT1E    BIT(7)

/* adcintflg, adcintflgclr and adcintovfclr bits */
#define HSADC_ADCINT1 BIT(0)

/* adcsocNctl bits */
#define HSADC_ADCSOCCTL_CHSEL GENMASK(19, 15)

/* adcppbNlimit bits */
#define HSADC_PPBLIMIT_LIMIT GENMASK(2, 0)

/* adcppbNconfig2 bits */
#define HSADC_PPBCONFIG2_SHIFT GENMASK(2, 0)

/* adcseqctl bits */
#define HSADC_ADCSEQCTL_SEQEND GENMASK(3, 0)

/* adcseqNconfig bits */
#define HSADC_SEQCONFIG_ACQPS     GENMASK(7, 0)
#define HSADC_SEQCONFIG_SEQSTART  GENMASK(18, 15)
#define HSADC_SEQCONFIG_SAMPCAPRESETDISABLE BIT(9)
#define HSADC_SEQCONFIG_SEQSWFRC  BIT(30)
#define HSADC_SEQCONFIG_SEQENABLE BIT(31)

#if defined(CONFIG_SOC_SERIES_MSPM33C)
#define HSADC_SEQCONFIG_TRIGSEL GENMASK(22, 20)
#else
#define HSADC_SEQCONFIG_TRIGSEL GENMASK(24, 20)
#endif

/* ACQPS field: [7:6] selects the window step and base, [5:0] the step count */
#define HSADC_ACQPS_RANGE GENMASK(7, 6)
#define HSADC_ACQPS_COUNT GENMASK(5, 0)

/* TRIGSEL value for software-only triggering */
#define HSADC_TRIGSEL_SOFTWARE 0U

/* Register offsets from the control register block base */
#define HSADC_PWREN           0x800
#define HSADC_RSTCTL          0x804
#define HSADC_ADCCTL1         0x1000
#define HSADC_ADCCTL2         0x1004
#define HSADC_ADCINTSEL       0x1010
#define HSADC_ADCINTFLG       0x101C
#define HSADC_ADCINTFLGCLR    0x1024
#define HSADC_ADCINTOVFCLR    0x102C
#define HSADC_ADCSOCCTL(n)    (0x104C + 0x4 * (n))
#define HSADC_PPBLIMIT(n)     (0x1200 + 0x40 * (n))
#define HSADC_PPBCONFIG2(n)   (0x1208 + 0x40 * (n))
#define HSADC_ADCSEQCTL       0x1320
#define HSADC_ADCSEQCONFIG(n) (0x1324 + 0x4 * (n))

/* Offset of conversion result n from the result register block base */
#define HSADC_RESULT(n) (0x2 * (n))

struct hsadc_channel_cfg {
	uint8_t acqps;
	bool configured;
};

/* Hardware-triggered sequencer, from a seq@N child node (N = 1..4 selects SEQn) */
struct hsadc_hw_seq {
	uint8_t channels[HSADC_MAX_SOCS];
	uint8_t acqps;
	uint8_t trigger;
	uint8_t start_soc;
	uint8_t num_soc;
	bool sample_cap_reset;
	bool enabled;
};

struct hsadc_data {
	struct adc_context ctx;
	const struct device *dev;
	uint16_t *buffer;
	uint16_t *repeat_buffer;
	struct hsadc_channel_cfg channel_cfg[HSADC_CHANNEL_MAX];
	uint32_t seq_cfg[HSADC_MAX_SEQS];
	uint8_t num_seqs;
	uint8_t num_socs;
	uint8_t ref_mode;
	bool busy;
};

struct hsadc_config {
	mem_addr_t base;
	mem_addr_t result;
	const struct pinctrl_dev_config *pinctrl;
	void (*irq_cfg_func)(void);
	const struct mspm0_sys_clock *clock_subsys;
	const struct device *vref;
	struct hsadc_hw_seq hw_seqs[HSADC_MAX_SEQS];
	uint8_t prescale;
	uint8_t prescale_field;
	uint8_t num_channels;
	uint8_t int1_sel;
	bool int1_en;
	bool int1_cont;
	bool int1_late_pulse;
	bool no_irq;
};

/* The vendor header reads base and result through a common prefix of this struct */
BUILD_ASSERT(offsetof(struct hsadc_config, base) == offsetof(struct ti_hsadc_regs_cfg, base));
BUILD_ASSERT(offsetof(struct hsadc_config, result) == offsetof(struct ti_hsadc_regs_cfg, result));

/* Encode an acquisition window, in clock cycles, into the ACQPS field */
static uint8_t hsadc_acqps_encode(uint32_t cycles)
{
	uint32_t range;
	uint32_t base;
	uint32_t step;

	if (cycles > 448U) {
		range = 3U;
		base = 448U;
		step = 16U;
	} else if (cycles > 192U) {
		range = 2U;
		base = 192U;
		step = 4U;
	} else if (cycles > 64U) {
		range = 1U;
		base = 64U;
		step = 2U;
	} else {
		return FIELD_PREP(HSADC_ACQPS_COUNT, cycles - 1U);
	}

	return FIELD_PREP(HSADC_ACQPS_RANGE, range) |
	       FIELD_PREP(HSADC_ACQPS_COUNT, DIV_ROUND_UP(cycles - base, step) - 1U);
}

static int hsadc_acq_time_to_cycles(const struct hsadc_config *config, uint16_t acq_time,
				    uint32_t *cycles)
{
	uint32_t clock_rate;
	uint32_t value;
	uint32_t min_cycles;
	int ret;

	if (acq_time == ADC_ACQ_TIME_DEFAULT) {
		acq_time = ADC_ACQ_TIME(ADC_ACQ_TIME_NANOSECONDS, HSADC_DEFAULT_ACQ_NS);
	}

	value = ADC_ACQ_TIME_VALUE(acq_time);

	switch (ADC_ACQ_TIME_UNIT(acq_time)) {
	case ADC_ACQ_TIME_TICKS:
		*cycles = value;
		break;
	case ADC_ACQ_TIME_MICROSECONDS:
		value *= 1000U;
		__fallthrough;
	case ADC_ACQ_TIME_NANOSECONDS:
		ret = clock_control_get_rate(DEVICE_DT_GET(DT_NODELABEL(ckm)),
					     (struct mspm0_sys_clock *)config->clock_subsys,
					     &clock_rate);
		if (ret < 0) {
			return ret;
		}

		*cycles = DIV_ROUND_UP((uint64_t)value * clock_rate, HSADC_NS_PER_SEC);
		break;
	default:
		return -EINVAL;
	}

	/* The window must last at least one ADC clock cycle */
	min_cycles = config->prescale;
	*cycles = MAX(*cycles, MAX(min_cycles, HSADC_MIN_ACQ_CYCLES));

	if (*cycles > HSADC_MAX_ACQ_CYCLES) {
		return -EINVAL;
	}

	return 0;
}

static void hsadc_isr(const struct device *dev)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	uint8_t i;

	if ((sys_read32(config->base + HSADC_ADCINTFLG) & HSADC_ADCINT1) == 0U) {
		LOG_ERR("unexpected interrupt");
		return;
	}

	/* Hardware-triggered sequences raise ADCINT1 with no read pending: only clear */
	if (!data->busy) {
		sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTOVFCLR);
		sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTFLGCLR);
		return;
	}

	for (i = 0; i < data->num_socs; i++) {
		data->buffer[i] = sys_read16(config->result + HSADC_RESULT(i));
	}

	sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTOVFCLR);
	sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTFLGCLR);

	data->busy = false;
	adc_context_on_sampling_done(&data->ctx, dev);
}

static bool hsadc_hw_seq_in_use(const struct hsadc_config *config)
{
	uint8_t i;

	for (i = 0; i < HSADC_MAX_SEQS; i++) {
		if (config->hw_seqs[i].enabled) {
			return true;
		}
	}

	return false;
}

static void adc_context_start_sampling(struct adc_context *ctx)
{
	struct hsadc_data *data = CONTAINER_OF(ctx, struct hsadc_data, ctx);
	const struct hsadc_config *config = data->dev->config;
	uint8_t i;

	sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTOVFCLR);
	sys_write32(HSADC_ADCINT1, config->base + HSADC_ADCINTFLGCLR);

	data->busy = true;

	/* All sequencers are forced together and run in priority order */
	for (i = 0; i < data->num_seqs; i++) {
		sys_write32(data->seq_cfg[i] | HSADC_SEQCONFIG_SEQSWFRC,
			    config->base + HSADC_ADCSEQCONFIG(i));
	}
}

static void adc_context_update_buffer_pointer(struct adc_context *ctx, bool repeat)
{
	struct hsadc_data *data = CONTAINER_OF(ctx, struct hsadc_data, ctx);

	if (repeat) {
		data->buffer = data->repeat_buffer;
	} else {
		data->buffer += data->num_socs;
	}
}

static int hsadc_set_reference(const struct device *dev, bool internal)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	uint8_t mode = internal ? HSADC_REF_INTERNAL : HSADC_REF_EXTERNAL;
	int ret;

	if (data->ref_mode == mode) {
		return 0;
	}

	/* The reference is shared by all channels of the instance */
	if (data->ref_mode != HSADC_REF_NONE) {
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_REGULATOR) && (config->vref != NULL)) {
		if (internal) {
			ret = regulator_enable(config->vref);
			if (ret < 0) {
				return ret;
			}
		} else if (regulator_is_enabled(config->vref)) {
			LOG_ERR("external reference requested, internal VREF is in use");
			return -EBUSY;
		}
	} else if (internal) {
		return -EINVAL;
	}

	data->ref_mode = mode;

	return 0;
}

static int hsadc_channel_setup(const struct device *dev, const struct adc_channel_cfg *channel_cfg)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	const uint8_t ch = channel_cfg->channel_id;
	uint32_t cycles;
	int ret;

	if ((ch >= config->num_channels) || channel_cfg->differential ||
	    (channel_cfg->gain != ADC_GAIN_1)) {
		return -EINVAL;
	}

	ret = hsadc_acq_time_to_cycles(config, channel_cfg->acquisition_time, &cycles);
	if (ret < 0) {
		return ret;
	}

	adc_context_lock(&data->ctx, false, NULL);

	switch (channel_cfg->reference) {
	case ADC_REF_INTERNAL:
		ret = hsadc_set_reference(dev, true);
		break;
	case ADC_REF_EXTERNAL0:
		ret = hsadc_set_reference(dev, false);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	if (ret == 0) {
		data->channel_cfg[ch].acqps = hsadc_acqps_encode(cycles);
		data->channel_cfg[ch].configured = true;
	}

	adc_context_release(&data->ctx, 0);

	return ret;
}

static int hsadc_config_sequence(const struct device *dev, const struct adc_sequence *seq)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	uint32_t channels = seq->channels;
	uint32_t seqs[HSADC_MAX_SEQS];
	uint8_t acqps = 0U;
	uint8_t num_seqs = 0U;
	uint8_t soc = 0U;
	uint8_t ch;
	uint8_t i;

	while (channels != 0U) {
		ch = find_lsb_set(channels) - 1;
		channels &= ~BIT(ch);

		if ((ch >= config->num_channels) || !data->channel_cfg[ch].configured) {
			return -EINVAL;
		}

		/* The acquisition window is a per-sequencer setting */
		if ((soc == 0U) || (data->channel_cfg[ch].acqps != acqps)) {
			if (num_seqs == HSADC_MAX_SEQS) {
				return -EINVAL;
			}

			acqps = data->channel_cfg[ch].acqps;
			seqs[num_seqs++] = FIELD_PREP(HSADC_SEQCONFIG_ACQPS, acqps) |
					   FIELD_PREP(HSADC_SEQCONFIG_SEQSTART, soc) |
					   FIELD_PREP(HSADC_SEQCONFIG_TRIGSEL,
						      HSADC_TRIGSEL_SOFTWARE);
		}

		sys_write32(FIELD_PREP(HSADC_ADCSOCCTL_CHSEL, ch),
			    config->base + HSADC_ADCSOCCTL(soc));
		soc++;
	}

	for (i = 0; i < num_seqs; i++) {
		data->seq_cfg[i] = seqs[i] | HSADC_SEQCONFIG_SEQENABLE;
		sys_write32(data->seq_cfg[i], config->base + HSADC_ADCSEQCONFIG(i));

		sys_write32(FIELD_PREP(HSADC_PPBLIMIT_LIMIT, seq->oversampling),
			    config->base + HSADC_PPBLIMIT(i));
		sys_write32(FIELD_PREP(HSADC_PPBCONFIG2_SHIFT, seq->oversampling),
			    config->base + HSADC_PPBCONFIG2(i));
	}

	for (; i < HSADC_MAX_SEQS; i++) {
		sys_write32(FIELD_PREP(HSADC_SEQCONFIG_SEQSTART, soc - 1U),
			    config->base + HSADC_ADCSEQCONFIG(i));
	}

	sys_write32(FIELD_PREP(HSADC_ADCSEQCTL_SEQEND, soc - 1U), config->base + HSADC_ADCSEQCTL);

	/* ADCINT1 is raised once the last SOC of the sequence has converted */
	sys_write32(HSADC_ADCINTSEL_INT1E |
			    (config->int1_cont ? HSADC_ADCINTSEL_INT1CONT : 0U) |
			    FIELD_PREP(HSADC_ADCINTSEL_INT1SEL, soc - 1U),
		    config->base + HSADC_ADCINTSEL);

	data->num_seqs = num_seqs;
	data->num_socs = soc;

	return 0;
}

static int hsadc_read_internal(const struct device *dev, const struct adc_sequence *sequence)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	uint8_t ch_count = POPCOUNT(sequence->channels);
	size_t exp_size;
	int ret;

	/* With ti,no-irq the application owns ADCINT1, so no completion can be signalled */
	if (config->no_irq) {
		return -ENOTSUP;
	}

	/* adc_read() rewrites SEQCONFIG and SOCCTL, which would clobber hardware sequences */
	if (hsadc_hw_seq_in_use(config)) {
		return -EBUSY;
	}

	if (sequence->resolution != HSADC_RESOLUTION) {
		return -EINVAL;
	}

	if ((ch_count == 0U) || (ch_count > HSADC_MAX_SOCS) ||
	    (sequence->oversampling > HSADC_MAX_OVERSAMPLING)) {
		return -EINVAL;
	}

	if (sequence->calibrate) {
		return -ENOTSUP;
	}

	exp_size = ch_count * sizeof(uint16_t);
	if (sequence->options != NULL) {
		exp_size *= (1 + sequence->options->extra_samplings);
	}

	if (sequence->buffer_size < exp_size) {
		return -ENOMEM;
	}

	ret = hsadc_config_sequence(dev, sequence);
	if (ret < 0) {
		return ret;
	}

	data->buffer = sequence->buffer;
	data->repeat_buffer = data->buffer;

	adc_context_start_read(&data->ctx, sequence);

	return adc_context_wait_for_completion(&data->ctx);
}

static int hsadc_read(const struct device *dev, const struct adc_sequence *sequence)
{
	struct hsadc_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, false, NULL);
	ret = hsadc_read_internal(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}

#ifdef CONFIG_ADC_ASYNC
static int hsadc_read_async(const struct device *dev, const struct adc_sequence *sequence,
			    struct k_poll_signal *async)
{
	struct hsadc_data *data = dev->data;
	int ret;

	adc_context_lock(&data->ctx, true, async);
	ret = hsadc_read_internal(dev, sequence);
	adc_context_release(&data->ctx, ret);

	return ret;
}
#endif

/* Program the hardware-triggered sequencers declared as seq@N children */
static void hsadc_hw_seq_init(const struct device *dev)
{
	const struct hsadc_config *config = dev->config;
	uint8_t end = 0U;
	bool any = false;
	uint8_t i;
	uint8_t k;

	for (i = 0; i < HSADC_MAX_SEQS; i++) {
		const struct hsadc_hw_seq *seq = &config->hw_seqs[i];

		if (!seq->enabled) {
			continue;
		}

		for (k = 0; k < seq->num_soc; k++) {
			sys_write32(FIELD_PREP(HSADC_ADCSOCCTL_CHSEL, seq->channels[k]),
				    config->base + HSADC_ADCSOCCTL(seq->start_soc + k));
		}

		sys_write32(FIELD_PREP(HSADC_SEQCONFIG_ACQPS, seq->acqps) |
				    FIELD_PREP(HSADC_SEQCONFIG_SEQSTART, seq->start_soc) |
				    FIELD_PREP(HSADC_SEQCONFIG_TRIGSEL, seq->trigger) |
				    (seq->sample_cap_reset ? 0U : HSADC_SEQCONFIG_SAMPCAPRESETDISABLE) |
				    HSADC_SEQCONFIG_SEQENABLE,
			    config->base + HSADC_ADCSEQCONFIG(i));

		end = MAX(end, seq->start_soc + seq->num_soc - 1U);
		any = true;
	}

	if (any) {
		sys_write32(FIELD_PREP(HSADC_ADCSEQCTL_SEQEND, end), config->base + HSADC_ADCSEQCTL);
	}
}

static int hsadc_init(const struct device *dev)
{
	struct hsadc_data *data = dev->data;
	const struct hsadc_config *config = dev->config;
	uint32_t intsel = 0U;
	int ret;

	data->dev = dev;

	ret = pinctrl_apply_state(config->pinctrl, PINCTRL_STATE_DEFAULT);
	if ((ret < 0) && (ret != -ENOENT)) {
		return ret;
	}

	sys_write32(FIELD_PREP(HSADC_RSTCTL_KEY, HSADC_RSTCTL_KEY_VAL_UNLOCK) |
			    HSADC_RSTCTL_RESETASSERT | HSADC_RSTCTL_RESETSTKYCLR,
		    config->base + HSADC_RSTCTL);
	sys_write32(FIELD_PREP(HSADC_PWREN_KEY, HSADC_PWREN_KEY_VAL_UNLOCK) | HSADC_PWREN_ENABLE,
		    config->base + HSADC_PWREN);
	msp_delay_peripheral_startup();

	sys_write32(FIELD_PREP(HSADC_ADCCTL2_PRESCALE, config->prescale_field),
		    config->base + HSADC_ADCCTL2);

	/* INTPULSEPOS stays set unless ti,int1-late-pulse, matching the previous behaviour */
	sys_write32((config->int1_late_pulse ? 0U : HSADC_ADCCTL1_INTPULSEPOS) |
			    HSADC_ADCCTL1_ADCPWDNZ,
		    config->base + HSADC_ADCCTL1);
	k_busy_wait(HSADC_POWERUP_DELAY_US);

	/* ADCINT1 source and mode are only written when set in devicetree */
	if (config->int1_en) {
		intsel |= HSADC_ADCINTSEL_INT1E |
			  FIELD_PREP(HSADC_ADCINTSEL_INT1SEL, config->int1_sel);
	}
	if (config->int1_cont) {
		intsel |= HSADC_ADCINTSEL_INT1CONT;
	}
	if (intsel != 0U) {
		sys_write32(intsel, config->base + HSADC_ADCINTSEL);
	}

	hsadc_hw_seq_init(dev);

	/* With ti,no-irq the application connects and enables ADCINT1 itself */
	if (!config->no_irq) {
		config->irq_cfg_func();
	}

	adc_context_unlock_unconditionally(&data->ctx);

	return 0;
}

#define HSADC_VREF_MV(inst)                                                                        \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, vref),                                             \
		    (DT_PROP(DT_INST_PHANDLE(inst, vref), regulator_uv) / 1000), (0))

#define HSADC_VREF_MV_OR(inst) | HSADC_VREF_MV(inst)

static DEVICE_API(adc, hsadc_driver_api) = {
	.channel_setup = hsadc_channel_setup,
	.read = hsadc_read,
	.ref_internal = (0 DT_INST_FOREACH_STATUS_OKAY(HSADC_VREF_MV_OR)),
	IF_ENABLED(CONFIG_ADC_ASYNC, (.read_async = hsadc_read_async,)) };

#define HSADC_VREF_DEV(inst)                                                                       \
	COND_CODE_1(DT_NODE_HAS_STATUS_OKAY(DT_INST_PHANDLE(inst, vref)),                          \
		    (DEVICE_DT_GET(DT_INST_PHANDLE(inst, vref))), (NULL))

/* Clock-prescale raw field: the ti,clk-prescale-raw value when present, else the classic
 * ti,clk-prescale encoding (field = 2 * (prescale - 1)). A raw value n maps to the
 * divider (n + 2) / 2, so raw 3 is /2.5 (see the PORTING_PLAN questions list).
 */
#define HSADC_PRESCALE_FIELD(inst)                                                                 \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, ti_clk_prescale_raw),                              \
		    (DT_INST_PROP(inst, ti_clk_prescale_raw)),                                     \
		    (2 * (DT_INST_PROP(inst, ti_clk_prescale) - 1)))

/* Divider used for the minimum acquisition window (rounded up for half steps) */
#define HSADC_PRESCALE_MIN(inst)                                                                   \
	COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, ti_clk_prescale_raw),                              \
		    ((DT_INST_PROP(inst, ti_clk_prescale_raw) + 3) / 2),                           \
		    (DT_INST_PROP(inst, ti_clk_prescale)))

/* seq@N child: reg selects the sequencer (SEQCONFIG(N)); only nodes with ti,trigger are
 * hardware sequences, other children (channel@N) are ignored by the driver.
 */
#define HSADC_HW_SEQ_ENTRY(seq)                                                                    \
	[DT_REG_ADDR(seq)] = {                                                                     \
		.channels = {DT_FOREACH_PROP_ELEM_SEP(seq, ti_soc_channels,                        \
						      HSADC_SOC_CH, (,))},                         \
		.acqps = DT_PROP(seq, ti_acqps),                                                   \
		.trigger = DT_PROP(seq, ti_trigger),                                               \
		.start_soc = DT_PROP(seq, ti_start_soc),                                           \
		.num_soc = DT_PROP(seq, ti_num_soc),                                               \
		.sample_cap_reset = DT_PROP(seq, ti_sample_cap_reset),                             \
		.enabled = true,                                                                   \
	},

#define HSADC_SOC_CH(seq, prop, idx) DT_PROP_BY_IDX(seq, prop, idx)

#define HSADC_HW_SEQ_CHECK(seq)                                                                    \
	BUILD_ASSERT(DT_REG_ADDR(seq) < HSADC_MAX_SEQS, "seq@N: N must be 0..3");                  \
	BUILD_ASSERT(DT_PROP(seq, ti_num_soc) == DT_PROP_LEN(seq, ti_soc_channels),                \
		     "ti,num-soc must match the length of ti,soc-channels");                       \
	BUILD_ASSERT(DT_PROP(seq, ti_start_soc) + DT_PROP(seq, ti_num_soc) <= HSADC_MAX_SOCS,      \
		     "seq@N: start-soc + num-soc exceeds 16 SOCs");

/* Only child nodes that carry ti,trigger are hardware sequences */
#define HSADC_HW_SEQ_ENTRY_OR_NONE(inst_seq)                                                       \
	COND_CODE_1(DT_NODE_HAS_PROP(inst_seq, ti_trigger), (HSADC_HW_SEQ_ENTRY(inst_seq)), ())

#define HSADC_HW_SEQ_CHECK_OR_NONE(inst_seq)                                                       \
	COND_CODE_1(DT_NODE_HAS_PROP(inst_seq, ti_trigger), (HSADC_HW_SEQ_CHECK(inst_seq)), ())

/*
 * ZEPHYR-PORT: with ti,no-irq the driver must not register ADCINT1 at all (the
 * application connects it). IRQ_CONNECT is a build-time ISR table entry, so the
 * registration is compiled out, not skipped at runtime.
 */
#define HSADC_IRQ_CFG_NAME(inst) hsadc_irq_cfg_##inst
#define HSADC_IRQ_CFG_BODY(inst)                                                                   \
	static void HSADC_IRQ_CFG_NAME(inst)(void)                                                 \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), hsadc_isr,            \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}
#define HSADC_IRQ_CFG_DEFINE_YES(inst) HSADC_IRQ_CFG_BODY(inst)
#define HSADC_IRQ_CFG_DEFINE_NO(inst)
#define HSADC_IRQ_CFG_DEFINE(inst)                                                                 \
	COND_CODE_1(DT_INST_PROP(inst, ti_no_irq), (HSADC_IRQ_CFG_DEFINE_NO(inst)),                \
		    (HSADC_IRQ_CFG_DEFINE_YES(inst)))
#define HSADC_IRQ_CFG_FUNC(inst)                                                                   \
	COND_CODE_1(DT_INST_PROP(inst, ti_no_irq), (NULL), (HSADC_IRQ_CFG_NAME(inst)))

#define HSADC_INIT(inst)                                                                           \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
                                                                                                   \
	BUILD_ASSERT(DT_INST_PROP(inst, ti_num_channels) <= HSADC_CHANNEL_MAX,                     \
		     "ti,num-channels exceeds the 32 channels of the ADC");                        \
                                                                                                   \
	BUILD_ASSERT(HSADC_PRESCALE_FIELD(inst) <= 15, "ti,clk-prescale-raw exceeds 4 bits");      \
                                                                                                   \
	DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, HSADC_HW_SEQ_CHECK_OR_NONE)                        \
                                                                                                   \
	HSADC_IRQ_CFG_DEFINE(inst)                                                                 \
                                                                                                   \
	static const struct mspm0_sys_clock hsadc_clock_##inst = MSPM0_CLOCK_SUBSYS_FN(inst);      \
                                                                                                   \
	static const struct hsadc_config hsadc_config_##inst = {                                   \
		.base = DT_INST_REG_ADDR_BY_NAME(inst, ctrl),                                      \
		.result = DT_INST_REG_ADDR_BY_NAME(inst, result),                                  \
		.pinctrl = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                   \
		.irq_cfg_func = HSADC_IRQ_CFG_FUNC(inst),                                          \
		.clock_subsys = &hsadc_clock_##inst,                                               \
		.vref = COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, vref),                             \
				    (HSADC_VREF_DEV(inst)), (NULL)),                               \
		.hw_seqs = {DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, HSADC_HW_SEQ_ENTRY_OR_NONE)},  \
		.prescale = HSADC_PRESCALE_MIN(inst),                                              \
		.prescale_field = HSADC_PRESCALE_FIELD(inst),                                      \
		.num_channels = DT_INST_PROP(inst, ti_num_channels),                               \
		.int1_sel = DT_INST_PROP_OR(inst, ti_int1_soc, 0),                                 \
		.int1_en = DT_INST_NODE_HAS_PROP(inst, ti_int1_soc),                               \
		.int1_cont = DT_INST_PROP(inst, ti_int1_continuous),                               \
		.int1_late_pulse = DT_INST_PROP(inst, ti_int1_late_pulse),                         \
		.no_irq = DT_INST_PROP(inst, ti_no_irq),                                           \
	};                                                                                         \
                                                                                                   \
	static struct hsadc_data hsadc_data_##inst = {                                             \
		ADC_CONTEXT_INIT_TIMER(hsadc_data_##inst, ctx),                                    \
		ADC_CONTEXT_INIT_LOCK(hsadc_data_##inst, ctx),                                     \
		ADC_CONTEXT_INIT_SYNC(hsadc_data_##inst, ctx),                                     \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, hsadc_init, NULL, &hsadc_data_##inst, &hsadc_config_##inst,    \
			      POST_KERNEL, CONFIG_ADC_INIT_PRIORITY, &hsadc_driver_api);

DT_INST_FOREACH_STATUS_OKAY(HSADC_INIT)
