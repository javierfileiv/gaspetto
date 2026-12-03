#pragma once

#include "CommandPacket.h"
#include "piece_thresholds.h"

#include <stdint.h>

/* Which piece each band carries. The bands ascend with the raw reading, so
 * this array is the single place where a name is bound to a physical family.
 * This batch was mounted with the opposite pole throughout, which puts the
 * greens at the bottom and the blues at the top; the operator asked for the
 * greens to be FORWARD and the reds LOOP_CALL, so the mapping follows the
 * measurement instead of asking twenty magnets to be flipped. Rebuilding the
 * pieces the other way round flips this array, nothing else.
 * BACKWARD has no band: no physical piece carries it, and the command stays
 * available for a program built another way */
static constexpr BoxPieceId BAND_TO_PIECE[5] = {
    BoxPieceId::FORWARD, /* band 0: green 4 mm, the most negative */
    BoxPieceId::TURN_RIGHT, /* band 1: yellow 2 mm */
    BoxPieceId::EMPTY, /* band 2: the slot's own idle level */
    BoxPieceId::LOOP_CALL, /* band 3: red 2 mm */
    BoxPieceId::TURN_LEFT, /* band 4: blue 4 mm, the most positive */
};

/* The four columns are the boundaries between the five bands; the first
 * band starts at GASPETTO_ADC_SLOT_FLOOR and the last ends at
 * GASPETTO_ADC_SLOT_MAX, so those two edges are not stored in the row */
inline bool piece_slot_calibrated(uint8_t slot)
{
    if (slot >= GASPETTO_ADC_SLOTS) {
        return false;
    }
    return GASPETTO_ADC_SLOT_THRESHOLDS[slot][GASPETTO_ADC_SLOT_COL_TURN_RIGHT] != 0U;
}

/* Lower edge of one band, in raw counts */
inline uint16_t piece_band_low(uint8_t slot, uint8_t band)
{
    if (band == 0U) {
        return GASPETTO_ADC_SLOT_FLOOR;
    }
    return GASPETTO_ADC_SLOT_THRESHOLDS[slot][band - 1U];
}

/* Upper edge of one band, in raw counts */
inline uint16_t piece_band_high(uint8_t slot, uint8_t band)
{
    if (band == 4U) {
        return GASPETTO_ADC_SLOT_MAX;
    }
    return GASPETTO_ADC_SLOT_THRESHOLDS[slot][band];
}

/* Decode one raw reading with this slot's row of the per-slot threshold
 * table. The columns are ascending piece starts, so a zero first column means
 * the slot is not calibrated: it decodes INVALID rather than guessing with a
 * global fallback. This is the only decode in the project: the bench
 * monitors, the bench scan and the production box all go through it, so a
 * label printed on the bench and a piece sent over the air can never come
 * from two different walks */
inline BoxPieceId piece_decode(uint8_t slot, int16_t raw)
{
    if ((slot >= GASPETTO_ADC_SLOTS) || (raw < 0) || !piece_slot_calibrated(slot)) {
        return BoxPieceId::INVALID;
    }

    const uint16_t reading = static_cast<uint16_t>(raw);
    if (reading < GASPETTO_ADC_SLOT_FLOOR) {
        return BoxPieceId::INVALID;
    }

    const uint16_t *row = GASPETTO_ADC_SLOT_THRESHOLDS[slot];
    for (uint8_t band = 0; band < 4; ++band) {
        if (reading < row[band]) {
            return BAND_TO_PIECE[band];
        }
    }

    /* The four boundaries are below the top band; the max is above any int16
     * reading */
    return BAND_TO_PIECE[4];
}

/* Reverse of piece_decode, used by the emulation to fabricate a reading that
 * decodes back to the piece: the middle of the band carrying it. A piece with
 * no band, or an uncalibrated slot, returns 0, which decodes INVALID */
inline uint16_t piece_raw_for_slot(uint8_t slot, BoxPieceId piece)
{
    if (!piece_slot_calibrated(slot)) {
        return 0;
    }

    for (uint8_t band = 0; band < 5; ++band) {
        if (BAND_TO_PIECE[band] != piece) {
            continue;
        }

        const uint32_t low = piece_band_low(slot, band);
        const uint32_t high = piece_band_high(slot, band);
        uint32_t middle = low + ((high - low) / 2U);

        /* Readings travel as int16_t, and the top band's max is 0xFFFF: the
         * clamp stays inside the band and keeps the value positive */
        if (middle > 32767U) {
            middle = 32767U;
        }

        return static_cast<uint16_t>(middle);
    }

    return 0;
}
