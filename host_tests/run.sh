#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(dirname "$SCRIPT_DIR")
OUTPUT="${TMPDIR:-/tmp}/p4_adsb_modes_decode_test"

cc -std=c11 -Wall -Wextra -Werror \
    -I"$PROJECT_DIR/components/aircraft_table/include" \
    -I"$PROJECT_DIR/components/compat_json/include" \
    -I"$PROJECT_DIR/components/modes_cpr/include" \
    -I"$PROJECT_DIR/components/modes_decode/include" \
    "$PROJECT_DIR/components/aircraft_table/aircraft_table.c" \
    "$PROJECT_DIR/components/compat_json/compat_json.c" \
    "$PROJECT_DIR/components/modes_cpr/modes_cpr.c" \
    "$PROJECT_DIR/components/modes_decode/modes_decode.c" \
    "$SCRIPT_DIR/test_modes_decode.c" \
    -lm \
    -o "$OUTPUT"

"$OUTPUT"

DEMOD_OUTPUT="${TMPDIR:-/tmp}/p4_adsb_modes_demod_test"

cc -std=c11 -Wall -Wextra -Werror \
    -I"$SCRIPT_DIR/stubs" \
    -I"$PROJECT_DIR/components/modes_demod/include" \
    "$PROJECT_DIR/components/modes_demod/modes_demod.c" \
    "$SCRIPT_DIR/test_modes_demod.c" \
    -lm \
    -o "$DEMOD_OUTPUT"

"$DEMOD_OUTPUT"
