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
 * columns in ascending raw order. The first edge of FORWARD and the close of
 * TURN_LEFT are the same in every row, so they are defines and the row holds
 * only the four measured boundaries:
 *   GASPETTO_ADC_SLOT_FLOOR : lower edge of FORWARD, below it INVALID
 *   COL_TURN_RIGHT : FORWARD ends, TURN_RIGHT starts
 *   COL_EMPTY      : TURN_RIGHT ends, EMPTY starts
 *   COL_LOOP_CALL  : EMPTY ends, LOOP_CALL starts
 *   COL_TURN_LEFT  : LOOP_CALL ends, TURN_LEFT starts
 *   GASPETTO_ADC_SLOT_MAX : closes the top band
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
#define GASPETTO_ADC_COLS 4

#define GASPETTO_ADC_SLOT_FLOOR 6900
#define GASPETTO_ADC_SLOT_MAX 0xFFFF

#define GASPETTO_ADC_SLOT_COL_TURN_RIGHT 0
#define GASPETTO_ADC_SLOT_COL_EMPTY 1
#define GASPETTO_ADC_SLOT_COL_LOOP_CALL 2
#define GASPETTO_ADC_SLOT_COL_TURN_LEFT 3

/* --- BEGIN GENERATED PER-SLOT ROWS --- */
static const uint16_t GASPETTO_ADC_SLOT_THRESHOLDS[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {
    /* slot 1 */ { 12215, 13200, 13480, 14330 }, /* validated */
    /* slot 2 */ { 11510, 12690, 13120, 14110 }, /* validated */
    /* slot 3 */ { 11220, 12615, 13260, 14510 }, /* validated */
    /* slot 4 */ { 11510, 12935, 13540, 14610 }, /* validated */
    /* slot 5 */ { 12040, 13240, 13560, 14610 }, /* validated */
    /* slot 6 */ { 11570, 13320, 13645, 14790 }, /* validated */
    /* slot 7 */ { 11225, 12735, 13230, 14590 }, /* validated */
    /* slot 8 */ { 11220, 12670, 13145, 14360 }, /* validated */
    /* slot 9 */ { 11390, 12755, 13205, 14405 }, /* validated */
    /* slot 10 */ { 10930, 12370, 12730, 14100 }, /* validated */
    /* slot 11 */ { 11235, 12710, 13195, 14385 }, /* validated */
    /* slot 12 */ { 11400, 12995, 13575, 15040 }, /* validated */
    /* slot 13 */ { 11200, 12815, 13115, 14400 }, /* validated */
    /* slot 14 */ { 11465, 12680, 13015, 14045 }, /* validated */
    /* slot 15 */ { 12065, 13095, 13350, 14385 }, /* validated */
    /* slot 16 */ { 11465, 12680, 13015, 14450 }, /* validated */
    /* slot 17 */ { 11700, 12940, 13465, 14350 }, /* validated */
    /* slot 18 */ { 11200, 12605, 13020, 14300 }, /* validated */
    /* slot 19 */ { 11200, 12815, 13320, 14335 }, /* validated */
    /* slot 20 */ { 11200, 12500, 13020, 14300 }, /* validated */
};
/* --- END GENERATED PER-SLOT ROWS --- */
