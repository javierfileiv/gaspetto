#include "Adafruit_ADS1X15.h"
#include "GBox.h"
#include "PieceProgram.h"
#include "Wire.h"
#include "board_presets.h"

#include <array>
#include <cstring>
#include <gtest/gtest.h>

namespace
{
size_t executedCommands(const ProgramPacket &packet)
{
    size_t executed = 0;

    for (uint8_t i = 0; i < packet.mainCount; ++i) {
        executed += (packet.main[i] == static_cast<uint8_t>(CommandId::LOOP_CALL)) ?
                            packet.loopCount :
                            1U;
    }

    return executed;
}
} /* namespace */

TEST(GBoxProgramBuilderTest, KeepsTheLoopZoneOutOfTheMainSequence)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::FORWARD;
    board[1] = BoxPieceId::TURN_RIGHT;
    board[2] = BoxPieceId::LOOP_CALL;
    board[3] = BoxPieceId::BACKWARD;

    board[12] = BoxPieceId::TURN_LEFT;
    board[13] = BoxPieceId::FORWARD;
    board[14] = BoxPieceId::BACKWARD;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    ASSERT_EQ(packet.mainCount, 4);
    EXPECT_EQ(packet.main[0], static_cast<uint8_t>(CommandId::MOTOR_FORWARD));
    EXPECT_EQ(packet.main[1], static_cast<uint8_t>(CommandId::MOTOR_TURN_RIGHT));
    EXPECT_EQ(packet.main[2], static_cast<uint8_t>(CommandId::LOOP_CALL));
    EXPECT_EQ(packet.main[3], static_cast<uint8_t>(CommandId::MOTOR_BACKWARD));

    ASSERT_EQ(packet.loopCount, 3);
    EXPECT_EQ(packet.loop[0], static_cast<uint8_t>(CommandId::MOTOR_TURN_LEFT));
    EXPECT_EQ(packet.loop[1], static_cast<uint8_t>(CommandId::MOTOR_FORWARD));
    EXPECT_EQ(packet.loop[2], static_cast<uint8_t>(CommandId::MOTOR_BACKWARD));

    EXPECT_EQ(executedCommands(packet), 6);
}

TEST(GBoxProgramBuilderTest, RejectsEmptyBoard)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_TRUE(isEmpty);
    EXPECT_EQ(packet.mainCount, 0);
    EXPECT_EQ(packet.loopCount, 0);
}

TEST(GBoxProgramBuilderTest, StopsAtEmptyBeforeAnyPiece)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = true;

    board[0] = BoxPieceId::EMPTY;
    board[1] = BoxPieceId::FORWARD; /* past the empty: never reached */

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_TRUE(isEmpty);
    EXPECT_EQ(packet.mainCount, 0);
}

TEST(GBoxProgramBuilderTest, StopsAtFirstEmptyInMainZone)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::FORWARD;
    board[1] = BoxPieceId::EMPTY;
    board[2] = BoxPieceId::TURN_RIGHT; /* past the empty: out of the program */

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    ASSERT_EQ(packet.mainCount, 1);
    EXPECT_EQ(packet.main[0], static_cast<uint8_t>(CommandId::MOTOR_FORWARD));
    EXPECT_EQ(packet.loopCount, 0);
}

TEST(GBoxProgramBuilderTest, StopsAtFirstEmptyInLoopZone)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::LOOP_CALL;

    board[12] = BoxPieceId::TURN_LEFT;
    board[13] = BoxPieceId::EMPTY;
    board[14] = BoxPieceId::FORWARD; /* past the empty: out of the program */

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    ASSERT_EQ(packet.mainCount, 1);
    EXPECT_EQ(packet.main[0], static_cast<uint8_t>(CommandId::LOOP_CALL));
    ASSERT_EQ(packet.loopCount, 1);
    EXPECT_EQ(packet.loop[0], static_cast<uint8_t>(CommandId::MOTOR_TURN_LEFT));
    EXPECT_EQ(executedCommands(packet), 1);
}

TEST(GBoxProgramBuilderTest, KeepsAFullBoardCompact)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    std::memcpy(board, gbox_test::kOverflowBoardPieces, sizeof(board));
    ProgramPacket packet{};
    bool isEmpty = false;

    /* Four loop calls over eight pieces execute 32 commands, but the wire
     * carries four markers and eight pieces */
    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    EXPECT_EQ(packet.mainCount, 4);
    EXPECT_EQ(packet.loopCount, 8);
    EXPECT_EQ(executedCommands(packet), 32);
}

TEST(GBoxProgramBuilderTest, IgnoresLoopCallInLoopAreaWhenNoOtherPieces)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::LOOP_CALL;
    board[12] = BoxPieceId::LOOP_CALL;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_TRUE(isEmpty);
    EXPECT_EQ(packet.mainCount, 1);
    EXPECT_EQ(packet.loopCount, 0);
}

TEST(GBoxProgramBuilderTest, IgnoresLoopCallInLoopArea)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::LOOP_CALL;
    board[12] = BoxPieceId::LOOP_CALL;
    board[13] = BoxPieceId::FORWARD;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    ASSERT_EQ(packet.mainCount, 1);
    ASSERT_EQ(packet.loopCount, 1);
    EXPECT_EQ(packet.loop[0], static_cast<uint8_t>(CommandId::MOTOR_FORWARD));
}

TEST(GBoxProgramBuilderTest, SupportsThreeLoopCallsWithFullLoopZone)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::LOOP_CALL;
    board[1] = BoxPieceId::LOOP_CALL;
    board[2] = BoxPieceId::LOOP_CALL;
    board[3] = BoxPieceId::BACKWARD;

    board[12] = BoxPieceId::FORWARD;
    board[13] = BoxPieceId::BACKWARD;
    board[14] = BoxPieceId::TURN_RIGHT;
    board[15] = BoxPieceId::TURN_LEFT;
    board[16] = BoxPieceId::BACKWARD;
    board[17] = BoxPieceId::FORWARD;
    board[18] = BoxPieceId::TURN_RIGHT;
    board[19] = BoxPieceId::BACKWARD;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    EXPECT_EQ(packet.mainCount, 4);
    EXPECT_EQ(packet.loopCount, 8);
    EXPECT_EQ(executedCommands(packet), 25);
}

TEST(GBoxProgramBuilderTest, BuildsFourthLoopCallWithFullLoopZone)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::LOOP_CALL;
    board[1] = BoxPieceId::LOOP_CALL;
    board[2] = BoxPieceId::LOOP_CALL;
    board[3] = BoxPieceId::LOOP_CALL;
    board[4] = BoxPieceId::BACKWARD;

    board[12] = BoxPieceId::FORWARD;
    board[13] = BoxPieceId::BACKWARD;
    board[14] = BoxPieceId::TURN_RIGHT;
    board[15] = BoxPieceId::TURN_LEFT;
    board[16] = BoxPieceId::BACKWARD;
    board[17] = BoxPieceId::FORWARD;
    board[18] = BoxPieceId::TURN_RIGHT;
    board[19] = BoxPieceId::BACKWARD;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    EXPECT_EQ(packet.mainCount, 5);
    EXPECT_EQ(packet.loopCount, 8);
    EXPECT_EQ(executedCommands(packet), 33);
}

TEST(GBoxProgramBuilderTest, BuildsAFullBoardWithoutTheExpansion)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    /* Every main slot loops over a full loop zone: 96 commands to execute,
     * twelve markers and eight pieces on the wire */
    for (std::size_t slot = 0; slot < BOX_MAIN_SLOTS; ++slot) {
        board[slot] = BoxPieceId::LOOP_CALL;
    }
    for (std::size_t slot = 0; slot < BOX_LOOP_SLOTS; ++slot) {
        board[BOX_MAIN_SLOTS + slot] = BoxPieceId::FORWARD;
    }

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    EXPECT_EQ(packet.mainCount, BOX_MAIN_SLOTS);
    EXPECT_EQ(packet.loopCount, BOX_LOOP_SLOTS);
    EXPECT_EQ(executedCommands(packet), BOX_MAX_EXECUTED_COMMANDS);
    EXPECT_EQ(executedCommands(packet), 96);
}

TEST(GBoxProgramBuilderTest, LeavesTheLoopZoneOutWhenNoMarkerCallsIt)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::FORWARD;
    board[12] = BoxPieceId::TURN_LEFT;
    board[13] = BoxPieceId::FORWARD;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    ASSERT_TRUE(ok);
    ASSERT_FALSE(isEmpty);
    EXPECT_EQ(packet.mainCount, 1);
    EXPECT_EQ(packet.loopCount, 0);
}

TEST(GBoxProgramBuilderTest, RejectsInvalidTokenInMainArea)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::INVALID;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_FALSE(isEmpty);
}

TEST(GBoxProgramBuilderTest, RejectsInvalidTokenInLoopArea)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = BoxPieceId::FORWARD;
    board[12] = BoxPieceId::INVALID;

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_FALSE(isEmpty);
}

TEST(GBoxProgramBuilderTest, RejectsUnknownMainTokenValue)
{
    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    ProgramPacket packet{};
    bool isEmpty = false;

    board[0] = static_cast<BoxPieceId>(0xFF);

    const bool ok = buildProgramFromPieces(board, packet, isEmpty);

    EXPECT_FALSE(ok);
    EXPECT_FALSE(isEmpty);
}

TEST(GBoxProgramBuilderTest, MapsSlotsToExpectedAdsBusesAndAddresses)
{
    AdsRouteInfo route{};

    /* Board wiring: slots 0-3 on 0x4B, 4-7 on 0x48, 8-11 on 0x4A, 12-15 on 0x49 */
    const uint8_t expectedAddress[16] = { 0x4B, 0x4B, 0x4B, 0x4B, 0x48, 0x48, 0x48, 0x48,
                                          0x4A, 0x4A, 0x4A, 0x4A, 0x49, 0x49, 0x49, 0x49 };

    for (std::size_t slot = 0; slot < 16; ++slot) {
        ASSERT_TRUE(GBox::routeForSlot(slot, route));
        EXPECT_FALSE(route.usesI2c3);
        EXPECT_EQ(route.address, expectedAddress[slot]);
        EXPECT_EQ(route.channel, static_cast<uint8_t>(slot % 4));
    }

    for (std::size_t slot = 16; slot < BOX_TOTAL_SLOTS; ++slot) {
        ASSERT_TRUE(GBox::routeForSlot(slot, route));
        EXPECT_TRUE(route.usesI2c3);
        EXPECT_EQ(route.address, 0x4A);
        EXPECT_EQ(route.channel, static_cast<uint8_t>(slot - 16));
    }

    EXPECT_FALSE(GBox::routeForSlot(BOX_TOTAL_SLOTS, route));
}

TEST(AdafruitAdsEmulationTest, AsyncReadReturnsMuxSelectedI2c3RawValue)
{
    Adafruit_ADS1115::resetPattern();
    Adafruit_ADS1115::setRawValue(16, 1234);
    Adafruit_ADS1115::setRawValue(19, 3210);

    TwoWire i2c3;
    Adafruit_ADS1115 ads;

    ASSERT_TRUE(ads.begin(0x4A, &i2c3));

    ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_0, false);
    EXPECT_TRUE(ads.conversionComplete());
    EXPECT_EQ(1234, ads.getLastConversionResults());

    ads.startADCReading(ADS1X15_REG_CONFIG_MUX_SINGLE_3, false);
    EXPECT_TRUE(ads.conversionComplete());
    EXPECT_EQ(3210, ads.getLastConversionResults());

    Adafruit_ADS1115::resetPattern();
}

TEST(AdafruitAdsEmulationTest, RejectsUnexpectedI2c3Address)
{
    TwoWire i2c3;
    Adafruit_ADS1115 ads;

    EXPECT_FALSE(ads.begin(0x48, &i2c3));
}
