#!/bin/bash
set -e
cd "$(dirname "$0")"
CC=${CC:-gcc}
echo "== test_adc_calib =="
$CC -std=c11 -Wall -Wextra -O1 -o "${TMPDIR:-/tmp}/test_adc_calib" test_adc_calib.c ../b91_adc_calib.c
"${TMPDIR:-/tmp}/test_adc_calib"
