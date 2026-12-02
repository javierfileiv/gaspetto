#include "piece_decode.h"

#include <cstdint>
#include <gtest/gtest.h>

namespace
{
/* Slot 1's row. The expectations are derived from it, so a recalibration does
 * not break the decode tests: the band order lives in BAND_TO_PIECE */
constexpr uint8_t kSlot = 0;

const uint16_t *row()
{
    return GASPETTO_ADC_SLOT_THRESHOLDS[kSlot];
}

bool calibrated()
{
    return row()[GASPETTO_ADC_SLOT_COL_FORWARD] != 0U;
}

/* A raw value inside a band: halfway between its lower edge and the next
 * boundary, with the sentinel clamped to the int16 range */
uint16_t raw_in_band(uint8_t band)
{
    uint32_t low = row()[BAND_START_COLUMNS[band]];
    uint32_t high = row()[BAND_START_COLUMNS[band + 1]];
    if (high > 32767U) {
        high = 32767U;
    }
    return static_cast<uint16_t>(low + (high - low) / 2);
}
} // namespace

TEST(PieceDecodeTest, EachBandDecodesToItsPiece)
{
    if (!calibrated()) {
        GTEST_SKIP() << "slot 1 is uncalibrated in this build";
    }

    for (uint8_t band = 0; band < 5; ++band) {
        EXPECT_EQ(piece_decode(kSlot, static_cast<int16_t>(raw_in_band(band))), BAND_TO_PIECE[band])
                << "band " << static_cast<int>(band);
    }
}

TEST(PieceDecodeTest, AThresholdBelongsToTheUpperBand)
{
    if (!calibrated()) {
        GTEST_SKIP() << "slot 1 is uncalibrated in this build";
    }

    const uint16_t boundary = row()[BAND_START_COLUMNS[1]];
    EXPECT_EQ(piece_decode(kSlot, static_cast<int16_t>(boundary - 1)), BAND_TO_PIECE[0]);
    EXPECT_EQ(piece_decode(kSlot, static_cast<int16_t>(boundary)), BAND_TO_PIECE[1]);
}

TEST(PieceDecodeTest, ReadingsOutsideTheRowAreInvalid)
{
    EXPECT_EQ(piece_decode(kSlot, -1), BoxPieceId::INVALID);
    EXPECT_EQ(piece_decode(kSlot, 65535), BoxPieceId::INVALID);
    EXPECT_EQ(piece_decode(GASPETTO_ADC_SLOTS, 12000), BoxPieceId::INVALID);

    if (calibrated()) {
        EXPECT_EQ(piece_decode(kSlot,
                               static_cast<int16_t>(row()[GASPETTO_ADC_SLOT_COL_FORWARD] - 1)),
                  BoxPieceId::INVALID);
    }
}

TEST(PieceDecodeTest, TheReverseFabricatesAReadingInTheSameBand)
{
    const BoxPieceId pieces[5] = { BoxPieceId::FORWARD, BoxPieceId::TURN_RIGHT, BoxPieceId::EMPTY,
                                   BoxPieceId::LOOP_CALL, BoxPieceId::TURN_LEFT };

    for (BoxPieceId piece : pieces) {
        const uint16_t raw = piece_raw_for_slot(kSlot, piece);

        EXPECT_NE(raw, 0U);
        EXPECT_EQ(piece_decode(kSlot, static_cast<int16_t>(raw)), piece);
    }
}

TEST(PieceDecodeTest, APieceWithoutABandHasNoReading)
{
    EXPECT_EQ(piece_raw_for_slot(kSlot, BoxPieceId::BACKWARD), 0U);
    EXPECT_EQ(piece_raw_for_slot(GASPETTO_ADC_SLOTS, BoxPieceId::FORWARD), 0U);
}
