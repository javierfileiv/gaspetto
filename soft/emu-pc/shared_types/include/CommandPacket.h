#pragma once

#include "CommandId.h"

#include <stddef.h>
#include <stdint.h>

constexpr size_t BOX_TOTAL_SLOTS = 20;
constexpr size_t BOX_MAIN_SLOTS = 12;
constexpr size_t BOX_LOOP_SLOTS = 8;
constexpr size_t BOX_LED_COUNT = 3;
constexpr size_t BOX_MAX_PAYLOAD_COMMANDS = 31;
/* A main slot that is a LOOP_CALL replays the whole loop zone, so a full board
 * executes BOX_MAIN_SLOTS * BOX_LOOP_SLOTS commands. The wire carries the two
 * zones, not the expansion: the car replays them and its queue holds the
 * largest program it can be asked to run */
constexpr size_t BOX_MAX_EXECUTED_COMMANDS = BOX_MAIN_SLOTS * BOX_LOOP_SLOTS;

enum class BoxPieceId : uint8_t {
    EMPTY = 0,
    FORWARD,
    BACKWARD,
    TURN_RIGHT,
    TURN_LEFT,
    LOOP_CALL,
    INVALID,
};

using BoxBoardPieces = BoxPieceId[BOX_TOTAL_SLOTS];

struct __attribute__((packed)) CommandPacket {
    uint8_t count;
    uint8_t commands[BOX_MAX_PAYLOAD_COMMANDS];
};

static_assert(sizeof(CommandPacket) == 32, "CommandPacket must fit in a single nRF24 payload");

/* The wire form of a whole program: the main zone in order, plus the loop zone
 * it replays wherever a main slot is LOOP_CALL. Twelve plus eight pieces fit a
 * single payload, so the box sends each piece once and the car expands the
 * loops into its command queue */
struct __attribute__((packed)) ProgramPacket {
    uint8_t tag; /* PacketTag::Program */
    uint8_t mainCount; /* at most BOX_MAIN_SLOTS */
    uint8_t loopCount; /* at most BOX_LOOP_SLOTS, 0 when nothing replays it */
    uint8_t main[BOX_MAIN_SLOTS]; /* CommandId, LOOP_CALL marks a replay */
    uint8_t loop[BOX_LOOP_SLOTS]; /* CommandId run at every replay marker */
    uint8_t reserved[9]; /* pad to the nRF24 payload width */
};

static_assert(sizeof(ProgramPacket) == 32, "ProgramPacket must fit in a single nRF24 payload");
