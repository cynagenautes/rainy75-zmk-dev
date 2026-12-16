/*
 * Copyright (c) 2026 scholzri
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host tests for the B91 ADC calibration decoding (b91_adc_calib.c), one
 * test per rule of Telink's user_calib_adc_vref().
 */

#include "../b91_adc_calib.h"
#include <stdio.h>

static int failed;
#define CHECK(cond)                                                                                \
	do {                                                                                       \
		if (!(cond)) {                                                                     \
			printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                     \
			failed++;                                                                  \
		}                                                                                  \
	} while (0)

#define FF 0xFF

/* Erased flash: no two-point value, one-point 920 + 255 + 255 = 1430 is out
 * of range, so the default. */
static void test_erased(void)
{
	const uint8_t b[7] = {FF, FF, FF, FF, FF, FF, FF};
	struct b91_adc_calib c = b91_adc_calib_decode(b);

	CHECK(c.kind == B91_ADC_CALIB_DEFAULT);
	CHECK(c.vref_mv == 1175 && c.offset_mv == 0);
}

/* Two-point: Vref = byte6 * 256 + byte5 + 1000, offset = byte4 - 20. */
static void test_two_point(void)
{
	const uint8_t b[7] = {FF, FF, FF, FF, 37, 0x88, 0x00};
	struct b91_adc_calib c = b91_adc_calib_decode(b);

	CHECK(c.kind == B91_ADC_CALIB_TWO_POINT);
	CHECK(c.vref_mv == 1136);
	CHECK(c.offset_mv == 17);
}

/* Two-point with a negative offset (byte 4 below 20). */
static void test_two_point_negative_offset(void)
{
	const uint8_t b[7] = {FF, FF, FF, FF, 5, 0xB4, 0x00};
	struct b91_adc_calib c = b91_adc_calib_decode(b);

	CHECK(c.kind == B91_ADC_CALIB_TWO_POINT);
	CHECK(c.vref_mv == 1180);
	CHECK(c.offset_mv == -15);
}

/* Two-point present but out of range: the default, no fallback to one-point
 * even with a valid one-point value. */
static void test_two_point_out_of_range(void)
{
	const uint8_t gain_high[7] = {0x80, 0x80, FF, FF, 37, 0x88, 0x01}; /* 1392 mV */
	const uint8_t off_high[7] = {0x80, 0x80, FF, FF, 127, 0x88, 0x00}; /* offset 107 */
	const uint8_t gain_low[7] = {0x80, 0x80, FF, FF, 37, 0x2F, 0x00};  /* 1047 mV */
	struct b91_adc_calib c;

	c = b91_adc_calib_decode(gain_high);
	CHECK(c.kind == B91_ADC_CALIB_DEFAULT && c.vref_mv == 1175);
	c = b91_adc_calib_decode(off_high);
	CHECK(c.kind == B91_ADC_CALIB_DEFAULT && c.vref_mv == 1175);
	c = b91_adc_calib_decode(gain_low);
	CHECK(c.kind == B91_ADC_CALIB_DEFAULT && c.vref_mv == 1175);
}

/* Byte 4 above 0x7F or gain bytes 0xFFFF: no two-point value. */
static void test_two_point_absent(void)
{
	const uint8_t b4_high[7] = {0x80, 0x80, FF, FF, 0x88, 0x25, 0x00};
	const uint8_t gain_ff[7] = {0x80, 0x80, FF, FF, 37, FF, FF};
	struct b91_adc_calib c;

	c = b91_adc_calib_decode(b4_high);
	CHECK(c.kind == B91_ADC_CALIB_ONE_POINT && c.vref_mv == 1176);
	c = b91_adc_calib_decode(gain_ff);
	CHECK(c.kind == B91_ADC_CALIB_ONE_POINT && c.vref_mv == 1176);
}

/* One-point: Vref = 920 + byte0 + byte1, range 1047 < Vref < 1300. */
static void test_one_point(void)
{
	const uint8_t ok[7] = {0xDD, 0x40, FF, FF, FF, FF, FF};  /* 920 + 221 + 64 */
	const uint8_t low[7] = {0x40, 0x40, FF, FF, FF, FF, FF}; /* 1048: in range */
	const uint8_t edge[7] = {0x40, 0x3F, FF, FF, FF, FF, FF}; /* 1047: out */
	struct b91_adc_calib c;

	c = b91_adc_calib_decode(ok);
	CHECK(c.kind == B91_ADC_CALIB_ONE_POINT && c.vref_mv == 1205 && c.offset_mv == 0);
	c = b91_adc_calib_decode(low);
	CHECK(c.kind == B91_ADC_CALIB_ONE_POINT && c.vref_mv == 1048);
	c = b91_adc_calib_decode(edge);
	CHECK(c.kind == B91_ADC_CALIB_DEFAULT && c.vref_mv == 1175);
}

/* Conversion: (code * 4 * Vref >> 13) + offset, clamped at 0. */
static void test_code_to_mv(void)
{
	struct b91_adc_calib def = {1175, 0, B91_ADC_CALIB_DEFAULT};
	struct b91_adc_calib cal = {1136, 17, B91_ADC_CALIB_TWO_POINT};
	struct b91_adc_calib neg = {1175, -15, B91_ADC_CALIB_TWO_POINT};

	CHECK(b91_adc_code_to_mv(0, &def) == 0);
	CHECK(b91_adc_code_to_mv(0x1FFF, &def) == (int)((0x1FFFu * 4 * 1175) >> 13));
	CHECK(b91_adc_code_to_mv(3700, &def) == 2122);
	CHECK(b91_adc_code_to_mv(3700, &cal) == 2052 + 17);
	CHECK(b91_adc_code_to_mv(1, &neg) == 0);
}

/* 8 samples: sorted, mean of the 3rd to the 6th; outliers do not count. */
static void test_filter(void)
{
	uint16_t same[8] = {3700, 3700, 3700, 3700, 3700, 3700, 3700, 3700};
	uint16_t outl[8] = {3700, 0, 3702, 8191, 3698, 3701, 3699, 0};
	uint16_t rnd[8] = {10, 11, 12, 13, 14, 15, 16, 17};   /* middle 12..15: 13.5 -> 14 */
	uint16_t three[3] = {30, 10, 20};
	uint16_t one[1] = {1234};
	uint16_t four[4] = {4, 100, 2, 3};                    /* middle 3, 4 -> 3.5 -> 4 */

	CHECK(b91_adc_filter(same, 8) == 3700);
	/* sorted: 0 0 3698 3699 3700 3701 3702 8191 -> (3698+3699+3700+3701)/4 */
	CHECK(b91_adc_filter(outl, 8) == 3700);
	CHECK(outl[0] == 0 && outl[7] == 8191);
	CHECK(b91_adc_filter(rnd, 8) == 14);
	CHECK(b91_adc_filter(three, 3) == 20);
	CHECK(b91_adc_filter(one, 1) == 1234);
	CHECK(b91_adc_filter(four, 4) == 4);
	CHECK(b91_adc_filter(one, 0) == 0);
}

int main(void)
{
	test_erased();
	test_two_point();
	test_two_point_negative_offset();
	test_two_point_out_of_range();
	test_two_point_absent();
	test_one_point();
	test_code_to_mv();
	test_filter();
	if (failed) {
		printf("%d check(s) failed\n", failed);
		return 1;
	}
	printf("OK\n");
	return 0;
}
