#pragma once

#include <stdint.h>

/* Piece ADC thresholds, ranges in raw ADS1115 counts at GAIN_ONE.
 * The current batch measures, from the lowest raw to the highest:
 *   FORWARD (green 4 mm) < TURN_RIGHT (yellow) < EMPTY
 *   < LOOP_CALL (red) < TURN_LEFT (blue 4 mm)
 *
 * The sensors idle at different levels, so no single threshold can separate
 * the bands on every slot at once. Decode therefore reads the per-slot table
 * below, and the band-to-piece mapping lives in piece_decode.h. BACKWARD has
 * no band: no physical piece carries it, so it stays a command but is never
 * decoded */

/* Per-slot ADC thresholds, raw counts at GAIN_ONE, one row per slot and
 * columns in ascending raw order. Each named column is the lower edge of the
 * band of that piece, and the decode walks the row until the first boundary
 * above the raw reading:
 *   COL_FORWARD    : lower edge of the FORWARD band, below it INVALID
 *   COL_TURN_RIGHT : FORWARD ends, TURN_RIGHT starts
 *   COL_EMPTY      : TURN_RIGHT ends, EMPTY starts
 *   COL_LOOP_CALL  : EMPTY ends, LOOP_CALL starts
 *   COL_TURN_LEFT  : LOOP_CALL ends, TURN_LEFT starts
 *   COL_SENTINEL   : 0xFFFF, closes the top band
 *
 * This batch measures, from the lowest raw to the highest:
 *   FORWARD (green 4 mm) < TURN_RIGHT (yellow) < EMPTY
 *   < LOOP_CALL (red) < TURN_LEFT (blue 4 mm)
 * A batch mounted the other way round would reverse both the column order
 * and BAND_TO_PIECE, and the names would still match the pieces.
 *
 * An all-zero row means the slot is not calibrated: it decodes INVALID
 * rather than guessing, so a slot without thresholds cannot inject a false
 * piece. Loop-zone rows are zero because those slots are not soldered.
 * GASPETTO_ADC_SLOTS must match BOX_TOTAL_SLOTS. */
#define GASPETTO_ADC_SLOTS 20
#define GASPETTO_ADC_COLS 6

#define GASPETTO_ADC_SLOT_COL_FORWARD 0
#define GASPETTO_ADC_SLOT_COL_TURN_RIGHT 1
#define GASPETTO_ADC_SLOT_COL_EMPTY 2
#define GASPETTO_ADC_SLOT_COL_LOOP_CALL 3
#define GASPETTO_ADC_SLOT_COL_TURN_LEFT 4
#define GASPETTO_ADC_SLOT_COL_SENTINEL 5

/* --- BEGIN GENERATED PER-SLOT ROWS --- */
static const uint16_t GASPETTO_ADC_SLOT_THRESHOLDS[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {
    /* slot 1 */ { 6900, 12215, 13200, 13480, 14330, 65535 }, /* tuned */
    /* slot 2 */ { 6900, 11510, 12690, 13120, 14110, 65535 }, /* tuned */
    /* slot 3 */ { 6900, 11220, 12615, 13260, 14510, 65535 }, /* tuned */
    /* slot 4 */ { 6900, 11510, 12935, 13540, 14670, 65535 }, /* tuned */
    /* slot 5 */ { 6900, 12040, 13240, 13560, 14680, 65535 }, /* tuned */
    /* slot 6 */ { 6900, 11570, 13320, 13645, 15040, 65535 }, /* tuned */
    /* slot 7 */ { 6900, 11665, 12805, 13285, 14220, 65535 }, /* compiled */
    /* slot 8 */ { 6900, 10945, 12690, 13390, 14800, 65535 }, /* compiled */
    /* slot 9 */ { 6900, 11280, 12825, 13450, 14715, 65535 }, /* compiled */
    /* slot 10 */ { 6900, 11115, 12380, 12845, 13965, 65535 }, /* compiled */
    /* slot 11 */ { 6900, 11260, 12740, 13235, 14700, 65535 }, /* compiled */
    /* slot 12 */ { 6900, 11190, 12995, 13575, 15040, 65535 }, /* tuned */
    /* slot 13 */ { 6900, 11455, 12770, 13275, 14405, 65535 }, /* compiled */
    /* slot 14 */ { 6900, 11670, 12720, 13155, 14050, 65535 }, /* compiled */
    /* slot 15 */ { 6900, 12065, 13095, 13545, 14385, 65535 }, /* compiled */
    /* slot 16 */ { 6900, 11900, 12905, 13320, 14180, 65535 }, /* compiled */
    /* slot 17 */ { 6900, 11700, 12940, 13465, 14465, 65535 }, /* compiled */
    /* slot 18 */ { 6900, 11565, 12605, 13020, 13925, 65535 }, /* compiled */
    /* slot 19 */ { 6900, 11595, 12815, 13320, 14335, 65535 }, /* compiled */
    /* slot 20 */ { 6900, 11680, 12610, 13025, 13790, 65535 }, /* compiled */
};
/* --- END GENERATED PER-SLOT ROWS --- */
