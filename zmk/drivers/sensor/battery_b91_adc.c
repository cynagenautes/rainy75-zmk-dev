/*
 * Copyright (c) 2025 scholzri
 * SPDX-License-Identifier: Apache-2.0
 *
 * Telink B91 SAR ADC battery voltage sensor.
 *
 * Reads battery voltage via the B91's 10-channel SAR ADC through a resistor
 * divider. ADC channel and divider ratio configured via devicetree.
 *
 * SAR ADC register sequences from TLSR9511B datasheet Section 11 + SDK.
 * Analog registers accessed via serial interface (not memory-mapped).
 * The setup follows the HAL's adc_gpio_sample_init() (hal_telink
 * tlsr9/drivers/B91/adc.c) step by step, which is also what the stock
 * firmware runs for PD1 (Vref 1.2 V, prescale 1/4); only the sample rate
 * differs (48 kHz here, 96 kHz there).
 *
 * Vref and offset come from the chip's factory calibration in flash
 * (calibration sector + 0xC0, 0xFE0C0 on 1 MB), decoded as Telink's SDK does
 * (b91_adc_calib.h); the stock firmware does the same at boot. Without a
 * valid value the SDK default 1175 mV applies.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "b91_adc_calib.h"

LOG_MODULE_REGISTER(bat_b91_adc, LOG_LEVEL_INF);

#define DT_DRV_COMPAT telink_b91_battery_adc

/* ========================================================================
 * Analog register access (serial interface)
 *
 * Same protocol as USB driver (usb_dc_b91.c) and BLE driver (b91_bt.c).
 * Duplicated here to keep drivers independent.
 * ======================================================================== */

#define ANA_ADDR_REG    0x80140180UL
#define ANA_CTRL_REG    0x80140182UL
#define ANA_LEN_REG     0x80140183UL
#define ANA_DATA_REG    0x80140184UL
#define ANA_CTRL_RW     BIT(5)  /* 1=write, 0=read */
#define ANA_CTRL_CYC    BIT(6)  /* cycle/trigger */
#define ANA_CTRL_BUSY   BIT(7)  /* busy status (same register) */
#define ANA_BUF_CNT_REG 0x80140188UL
#define ANA_TX_BUFCNT   0xF0    /* bits 4-7: TX buffer count */

/* Digital reset register 3 (B91 soc.h: reg_rst3 = 0x1401e3, BIT(6) = SARADC) */
#define REG_RST3        0x801401E3UL

/* GPIO group registers (hal gpio_reg.h): one byte each at base + offset.
 * The input enable of PD is an analog register (areg_gpio_pd_ie). */
#define GPIO_PB_BASE    0x80140308UL
#define GPIO_PD_BASE    0x80140318UL
#define GPIO_REG_IE     1
#define GPIO_REG_OEN    2   /* 1 = output off */
#define GPIO_REG_OUT    3
#define GPIO_REG_FUNC   6   /* 1 = GPIO function */
#define ANA_GPIO_PD_IE  0xC0

static void ana_wait(void)
{
	while (sys_read8(ANA_CTRL_REG) & ANA_CTRL_BUSY) {
	}
}

static void ana_wait_txbuf(void)
{
	while (!(sys_read8(ANA_BUF_CNT_REG) & ANA_TX_BUFCNT)) {
	}
}

static uint8_t ana_read(uint8_t addr)
{
	unsigned int key = irq_lock();

	sys_write8(addr, ANA_ADDR_REG);
	sys_write8(1, ANA_LEN_REG);
	sys_write8(ANA_CTRL_CYC, ANA_CTRL_REG);
	ana_wait();
	uint8_t val = sys_read8(ANA_DATA_REG);

	irq_unlock(key);
	return val;
}

static void ana_write(uint8_t addr, uint8_t data)
{
	unsigned int key = irq_lock();

	sys_write8(addr, ANA_ADDR_REG);
	sys_write8(data, ANA_DATA_REG);
	ana_wait_txbuf();
	sys_write8(ANA_CTRL_CYC | ANA_CTRL_RW, ANA_CTRL_REG);
	ana_wait();
	sys_write8(0, ANA_CTRL_REG);

	irq_unlock(key);
}

/* ========================================================================
 * SAR ADC initialization (datasheet Section 11.4)
 * ======================================================================== */

/* The ADC input pin as the HAL's adc_pin_config(ADC_GPIO_MODE) sets it: GPIO
 * function, digital input off, output off, level low. Without this the pin
 * keeps its reset state (Zephyr does not run the HAL's gpio_init()), and a
 * digital input left on at a mid-rail voltage can leak and shift the reading.
 * Channels (HAL adc_input_pin_def_e): 1..8 = PB0..PB7, 9..10 = PD0..PD1;
 * the others (temperature sensor, VBAT) have no pin. */
static void adc_pin_config(uint8_t channel)
{
	mem_addr_t base;
	uint8_t bit;
	bool pd;

	if (channel >= 1 && channel <= 8) {
		base = GPIO_PB_BASE;
		bit = BIT(channel - 1);
		pd = false;
	} else if (channel == 9 || channel == 10) {
		base = GPIO_PD_BASE;
		bit = BIT(channel - 9);
		pd = true;
	} else {
		return;
	}

	unsigned int key = irq_lock();

	sys_write8(sys_read8(base + GPIO_REG_FUNC) | bit, base + GPIO_REG_FUNC);
	if (!pd) {
		sys_write8(sys_read8(base + GPIO_REG_IE) & ~bit, base + GPIO_REG_IE);
	}
	sys_write8(sys_read8(base + GPIO_REG_OEN) | bit, base + GPIO_REG_OEN);
	sys_write8(sys_read8(base + GPIO_REG_OUT) & ~bit, base + GPIO_REG_OUT);
	irq_unlock(key);

	if (pd) {
		ana_write(ANA_GPIO_PD_IE, ana_read(ANA_GPIO_PD_IE) & ~bit);
	}
}

static void adc_init(uint8_t channel)
{
	/* Power off ADC */
	ana_write(0xFC, ana_read(0xFC) | BIT(5));

	/* Reset SARADC block (irq_lock protects shared reg_rst3 bits like ZB) */
	unsigned int key = irq_lock();
	sys_write8(sys_read8(REG_RST3) & ~BIT(6), REG_RST3);
	sys_write8(sys_read8(REG_RST3) | BIT(6), REG_RST3);
	irq_unlock(key);

	/* Enable 24MHz clock to SAR ADC */
	ana_write(0x82, ana_read(0x82) | BIT(6));

	/* Clock divider: 24MHz/(5+1) = 4 MHz ADC clock */
	ana_write(0xF4, 5);

	/* Vref = 1.2V, with its bias current trim (HAL adc_set_ref_voltage():
	 * Vref buffer 150 %, comparator preamp 100 %, bits[5:0] = 0x3D) */
	ana_write(0xEA, 0x02);
	ana_write(0xFA, (ana_read(0xFA) & 0xC0) | 0x3D);

	/* Prescale 1/4 (bits[7:6] = 0x02) */
	ana_write(0xFA, (ana_read(0xFA) & 0x3F) | (0x02 << 6));

	/* Resolution: 14-bit */
	ana_write(0xEC, (ana_read(0xEC) & 0xFC) | 0x03);

	/* Differential mode */
	ana_write(0xEC, ana_read(0xEC) | BIT(6));

	/* Sampling cycles: 12 cycles @ 4MHz = 3us */
	ana_write(0xEE, 3);

	/* Capture timing: r_max_mc = 490 -> 20.4us -> ~48 kHz */
	ana_write(0xEF, 490 & 0xFF);                          /* r_max_mc[7:0] */
	ana_write(0xF1, ((490 >> 8) << 6) | 10);              /* r_max_mc[9:8] | r_max_s */

	/* Enable Misc channel, max state index = 2 */
	ana_write(0xF2, BIT(2) | (0x02 << 4));

	/* VBAT divider off (bits[3:2] = 0): the divider is external */
	ana_write(0xF9, ana_read(0xF9) & ~0x0C);

	/* The input pin as an analog input */
	adc_pin_config(channel);

	/* Power on ADC */
	ana_write(0xFC, ana_read(0xFC) & ~BIT(5));

	/* Wait for ADC to stabilize */
	k_busy_wait(1000);
}

/* ========================================================================
 * Read single ADC channel
 * ======================================================================== */

/* Per-chip ADC calibration (b91_adc_calib.h), loaded once at init. */
static struct b91_adc_calib adc_cal = {
	.vref_mv = B91_ADC_VREF_DEFAULT_MV,
	.offset_mv = 0,
	.kind = B91_ADC_CALIB_DEFAULT,
};

/* The calibration sector sits 8 KB below the end of the flash (0xFE000 on
 * 1 MB), as in the SDK's flash-size table (0x7E000, 0xFE000, 0x1FE000...). */
#define CALIB_FLASH_NODE DT_CHOSEN(zephyr_flash)
#define CALIB_ADDR (DT_REG_SIZE(CALIB_FLASH_NODE) - B91_ADC_CALIB_SECTOR_BACK + B91_ADC_CALIB_OFFSET)

static void adc_calib_load(void)
{
	const struct device *flash = DEVICE_DT_GET(DT_CHOSEN(zephyr_flash_controller));
	uint8_t b[B91_ADC_CALIB_LEN];
	int ret;

	if (!device_is_ready(flash)) {
		LOG_WRN("ADC calibration: flash not ready, Vref %u mV", adc_cal.vref_mv);
		return;
	}
	ret = flash_read(flash, CALIB_ADDR, b, sizeof(b));
	if (ret < 0) {
		LOG_WRN("ADC calibration: read 0x%x failed (%d), Vref %u mV",
			(unsigned int)CALIB_ADDR, ret, adc_cal.vref_mv);
		return;
	}
	adc_cal = b91_adc_calib_decode(b);
	LOG_INF("ADC calibration at 0x%x: %s, Vref %u mV, offset %d mV",
		(unsigned int)CALIB_ADDR,
		adc_cal.kind == B91_ADC_CALIB_TWO_POINT   ? "two-point"
		: adc_cal.kind == B91_ADC_CALIB_ONE_POINT ? "one-point"
							   : "none (default)",
		adc_cal.vref_mv, adc_cal.offset_mv);
}

/* Samples per reading and the gap between them. The HAL asks for more than
 * two sample periods between two reads (48 kHz: 2 x 20.8 us). The stock
 * firmware takes 8 samples, 21 us apart at 96 kHz, and sorts them. */
#define ADC_SAMPLES       8
#define ADC_SAMPLE_GAP_US 50

/* One raw 13-bit code; a negative value (bit 13 = sign) counts as 0. */
static uint16_t adc_read_code(void)
{
	/* Lock ADC output register */
	ana_write(0xF3, ana_read(0xF3) | BIT(0));

	/* Read 16-bit result */
	uint16_t code = ana_read(0xF7) | ((uint16_t)ana_read(0xF8) << 8);

	/* Unlock */
	ana_write(0xF3, ana_read(0xF3) & ~BIT(0));

	return (code & BIT(13)) ? 0 : (code & 0x1FFF);
}

static int adc_read_channel(uint8_t channel_code)
{
	uint16_t codes[ADC_SAMPLES];

	/* Set input: positive = channel, negative = GND (0xF) */
	ana_write(0xEB, (channel_code << 4) | 0x0F);

	/* Wait for settling + conversion */
	k_busy_wait(200);

	for (int i = 0; i < ADC_SAMPLES; i++) {
		if (i > 0) {
			k_busy_wait(ADC_SAMPLE_GAP_US);
		}
		codes[i] = adc_read_code();
	}

	/* Sorted, mean of the middle four, then to millivolts:
	 * mv = (code x prescale x Vref) >> 13 + offset, prescale = 4 (1/4
	 * scaling), Vref and offset from the chip's calibration (1175 mV, 0
	 * without one). */
	return b91_adc_code_to_mv(b91_adc_filter(codes, ADC_SAMPLES), &adc_cal);
}

/* ========================================================================
 * Battery sensor driver (Zephyr sensor API)
 * ======================================================================== */

struct b91_battery_config {
	uint8_t adc_channel;
	uint16_t div_num;
	uint16_t div_den;
	uint16_t full_mv;
	uint16_t empty_mv;
};

struct b91_battery_data {
	int voltage_mv;
	int state_of_charge;
};

static K_MUTEX_DEFINE(adc_lock);

static int b91_battery_sample_fetch(const struct device *dev,
				    enum sensor_channel chan)
{
	const struct b91_battery_config *cfg = dev->config;
	struct b91_battery_data *data = dev->data;

	if (chan != SENSOR_CHAN_ALL &&
	    chan != SENSOR_CHAN_GAUGE_VOLTAGE &&
	    chan != SENSOR_CHAN_GAUGE_STATE_OF_CHARGE) {
		return -ENOTSUP;
	}

	/* One reader at a time: ZMK's battery work (system work queue) and the
	 * mcumgr statistics (group 66 "mv", mcumgr thread) both fetch, and the
	 * lock / read / unlock sequence of a sample must not interleave. */
	k_mutex_lock(&adc_lock, K_FOREVER);

	int pin_mv = adc_read_channel(cfg->adc_channel);

	/* Undo voltage divider: battery_mv = pin_mv x den / num */
	data->voltage_mv = pin_mv * cfg->div_den / cfg->div_num;

	/* Linear percentage */
	int range = cfg->full_mv - cfg->empty_mv;
	if (range <= 0) {
		data->state_of_charge = 0;
	} else {
		data->state_of_charge = (data->voltage_mv - cfg->empty_mv) * 100 / range;
		data->state_of_charge = CLAMP(data->state_of_charge, 0, 100);
	}

	LOG_DBG("Battery: %d mV (%d%%)", data->voltage_mv, data->state_of_charge);
	k_mutex_unlock(&adc_lock);
	return 0;
}

static int b91_battery_channel_get(const struct device *dev,
				   enum sensor_channel chan,
				   struct sensor_value *val)
{
	struct b91_battery_data *data = dev->data;

	switch (chan) {
	case SENSOR_CHAN_GAUGE_VOLTAGE:
		val->val1 = data->voltage_mv / 1000;
		val->val2 = (data->voltage_mv % 1000) * 1000;
		return 0;
	case SENSOR_CHAN_GAUGE_STATE_OF_CHARGE:
		val->val1 = data->state_of_charge;
		val->val2 = 0;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int b91_battery_init(const struct device *dev)
{
	const struct b91_battery_config *cfg = dev->config;

	adc_calib_load();
	adc_init(cfg->adc_channel);

	LOG_INF("Battery sensor: ADC ch 0x%x, divider %d/%d, range %d-%d mV",
		cfg->adc_channel, cfg->div_num, cfg->div_den,
		cfg->empty_mv, cfg->full_mv);

	return 0;
}

static DEVICE_API(sensor, b91_battery_api) = {
	.sample_fetch = b91_battery_sample_fetch,
	.channel_get = b91_battery_channel_get,
};

#define B91_BATTERY_INIT(inst)                                              \
	static const struct b91_battery_config b91_bat_cfg_##inst = {           \
		.adc_channel = DT_INST_PROP(inst, adc_channel),                     \
		.div_num = DT_INST_PROP(inst, divider_numerator),                   \
		.div_den = DT_INST_PROP(inst, divider_denominator),                 \
		.full_mv = DT_INST_PROP(inst, full_mv),                             \
		.empty_mv = DT_INST_PROP(inst, empty_mv),                           \
	};                                                                      \
	static struct b91_battery_data b91_bat_data_##inst;                     \
	DEVICE_DT_INST_DEFINE(inst, b91_battery_init, NULL,                     \
			      &b91_bat_data_##inst, &b91_bat_cfg_##inst,        \
			      POST_KERNEL,                                      \
			      CONFIG_SENSOR_INIT_PRIORITY,                      \
			      &b91_battery_api);

DT_INST_FOREACH_STATUS_OKAY(B91_BATTERY_INIT)
