#include "PieceProgram.h"

#include <stddef.h>
#include <stdint.h>

namespace
{

CommandId pieceToCommand(BoxPieceId piece)
{
    switch (piece) {
    case BoxPieceId::FORWARD:
        return CommandId::MOTOR_FORWARD;
    case BoxPieceId::BACKWARD:
        return CommandId::MOTOR_BACKWARD;
    case BoxPieceId::TURN_RIGHT:
        return CommandId::MOTOR_TURN_RIGHT;
    case BoxPieceId::TURN_LEFT:
        return CommandId::MOTOR_TURN_LEFT;
    case BoxPieceId::LOOP_CALL:
        return CommandId::LOOP_CALL;
    default:
        return CommandId::NONE;
    }
}

bool isKnownPiece(BoxPieceId piece)
{
    switch (piece) {
    case BoxPieceId::EMPTY:
    case BoxPieceId::FORWARD:
    case BoxPieceId::BACKWARD:
    case BoxPieceId::TURN_RIGHT:
    case BoxPieceId::TURN_LEFT:
    case BoxPieceId::LOOP_CALL:
        return true;
    default:
        return false;
    }
}

/* The caller already rejected EMPTY and unknown pieces */
bool appendMainPiece(ProgramPacket &packet, BoxPieceId piece)
{
    if (packet.mainCount >= BOX_MAIN_SLOTS) {
        return false;
    }

    packet.main[packet.mainCount] = static_cast<uint8_t>(pieceToCommand(piece));
    ++packet.mainCount;
    return true;
}

} /* namespace */

bool buildProgramFromPieces(const BoxBoardPieces &boardPieces, ProgramPacket &packet, bool &isEmpty)
{
    BoxPieceId loopPieces[BOX_LOOP_SLOTS] = {};
    bool needsLoop = false;
    size_t executed = 0;

    packet = ProgramPacket{};

    /* Validate the loop zone even when no marker replays it: an INVALID piece
     * anywhere on the board is a scan error, not a silent no-op */
    for (size_t slot = 0; slot < BOX_LOOP_SLOTS; ++slot) {
        loopPieces[slot] = boardPieces[BOX_MAIN_SLOTS + slot];
        if (!isKnownPiece(loopPieces[slot])) {
            isEmpty = false;
            return false;
        }
        if (loopPieces[slot] == BoxPieceId::LOOP_CALL) {
            loopPieces[slot] = BoxPieceId::EMPTY;
        }
    }

    for (size_t slot = 0; slot < BOX_MAIN_SLOTS; ++slot) {
        const BoxPieceId piece = boardPieces[slot];

        if (piece == BoxPieceId::EMPTY) {
            break;
        }

        if (!isKnownPiece(piece)) {
            isEmpty = false;
            return false;
        }

        if (piece == BoxPieceId::LOOP_CALL) {
            needsLoop = true;
        }

        if (!appendMainPiece(packet, piece)) {
            isEmpty = false;
            return false;
        }
    }

    /* The loop zone is only worth sending when a main slot replays it, and
     * the raw board slot ends the walk: a normalized LOOP_CALL is a piece
     * that contributes nothing, not an empty slot */
    if (needsLoop) {
        for (size_t slot = 0; slot < BOX_LOOP_SLOTS; ++slot) {
            if (boardPieces[BOX_MAIN_SLOTS + slot] == BoxPieceId::EMPTY) {
                break;
            }

            if (loopPieces[slot] == BoxPieceId::EMPTY) {
                continue;
            }

            packet.loop[packet.loopCount] = static_cast<uint8_t>(pieceToCommand(loopPieces[slot]));
            ++packet.loopCount;
        }
    }

    for (size_t slot = 0; slot < packet.mainCount; ++slot) {
        executed += (packet.main[slot] == static_cast<uint8_t>(CommandId::LOOP_CALL)) ?
                            packet.loopCount :
                            1U;
    }

    isEmpty = executed == 0;
    return !isEmpty;
}
