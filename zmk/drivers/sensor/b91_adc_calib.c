/*
 * Copyright (c) 2026 scholzri
 * SPDX-License-Identifier: Apache-2.0
 *
 * B91 per-chip ADC calibration decoding, see b91_adc_calib.h.
 */

#include "b91_adc_calib.h"

struct b91_adc_calib b91_adc_calib_decode(const uint8_t b[B91_ADC_CALIB_LEN])
{
	struct b91_adc_calib cal = {
		.vref_mv = B91_ADC_VREF_DEFAULT_MV,
		.offset_mv = 0,
		.kind = B91_ADC_CALIB_DEFAULT,
	};
	uint16_t gain_bytes = (uint16_t)((b[6] << 8) | b[5]);

	if (b[4] != 0xFF && b[4] <= 0x7F && gain_bytes != 0xFFFF) {
		/* Two-point: present. Out of range keeps the default, as the SDK. */
		int vref = gain_bytes + 1000;
		int offset = (int)b[4] - 20;

		if (vref > 1047 && vref < 1300 && offset > -20 && offset < 107) {
			cal.vref_mv = (uint16_t)vref;
			cal.offset_mv = (int8_t)offset;
			cal.kind = B91_ADC_CALIB_TWO_POINT;
		}
		return cal;
	}

	/* One-point (the SDK's eFuse step comes first there; not read here). */
	int vref = 920 + b[0] + b[1];

	if (vref > 1047 && vref < 1300) {
		cal.vref_mv = (uint16_t)vref;
		cal.kind = B91_ADC_CALIB_ONE_POINT;
	}
	return cal;
}

int b91_adc_code_to_mv(uint16_t code, const struct b91_adc_calib *cal)
{
	int mv = (int)(((uint32_t)code * 4u * cal->vref_mv) >> 13) + cal->offset_mv;

	return mv < 0 ? 0 : mv;
}
