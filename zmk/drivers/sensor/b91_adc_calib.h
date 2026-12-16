/*
 * Copyright (c) 2026 scholzri
 * SPDX-License-Identifier: Apache-2.0
 *
 * Per-chip ADC calibration of the B91 (TLSR9511), as Telink factory-writes it
 * to flash: 7 bytes at the calibration sector + 0xC0 (0xFE0C0 on 1 MB flash).
 * Pure decoding, host tested (tests/run_host_tests.sh).
 *
 * The rules are those of Telink's SDK, user_calib_adc_vref() in tl_ble_sdk
 * vendor/common/ble_flash.c, which the stock firmware runs at boot:
 *   two-point (byte 4 != 0xFF, byte 4 <= 0x7F, bytes 5..6 != 0xFFFF):
 *       Vref = byte6 * 256 + byte5 + 1000 mV, offset = byte4 - 20 mV,
 *       used when 1047 < Vref < 1300 and -20 < offset < 107;
 *       otherwise the default (the SDK does not fall back to one-point then)
 *   one-point (no two-point value):
 *       Vref = 920 + byte0 + byte1 mV, used when 1047 < Vref < 1300
 *   default: Vref 1175 mV, offset 0.
 * The SDK tries the chip's eFuse value before the one-point flash value; this
 * driver has no eFuse reader, so it goes straight to one-point.
 */

#ifndef B91_ADC_CALIB_H
#define B91_ADC_CALIB_H

#include <stdint.h>

#define B91_ADC_CALIB_LEN          7
#define B91_ADC_CALIB_OFFSET       0xC0    /* within the calibration sector */
#define B91_ADC_CALIB_SECTOR_BACK  0x2000  /* sector = flash size - 0x2000 */
#define B91_ADC_VREF_DEFAULT_MV    1175

enum b91_adc_calib_kind {
	B91_ADC_CALIB_DEFAULT = 0,
	B91_ADC_CALIB_ONE_POINT = 1,
	B91_ADC_CALIB_TWO_POINT = 2,
};

struct b91_adc_calib {
	uint16_t vref_mv;
	int8_t offset_mv;
	enum b91_adc_calib_kind kind;
};

/* Decode the 7 calibration bytes. */
struct b91_adc_calib b91_adc_calib_decode(const uint8_t b[B91_ADC_CALIB_LEN]);

/* Pin voltage of a 13-bit ADC code with prescale 1/4:
 * (code * 4 * Vref >> 13) + offset, never below 0 (as the SDK's
 * adc_calculate_voltage()). */
int b91_adc_code_to_mv(uint16_t code, const struct b91_adc_calib *cal);

/* One reading from n raw codes (n >= 1): sorts codes[] in place and returns
 * the mean of the middle half (n = 8: the 3rd to the 6th), so single outliers
 * on either side do not count. The stock firmware takes 8 samples and sorts
 * them the same way; the middle-four mean is the Telink SDK samples' rule.
 * With n < 4 it is the mean of all. */
uint16_t b91_adc_filter(uint16_t *codes, unsigned int n);

#endif /* B91_ADC_CALIB_H */
