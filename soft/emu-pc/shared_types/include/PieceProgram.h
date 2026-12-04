#pragma once

#include "CommandPacket.h"

/* Program building from a scanned board, shared between the production GBox
 * and the bench so both produce the same program from the same board. The
 * main zone (BOX_MAIN_SLOTS) is walked in order and stops at the first EMPTY;
 * a LOOP_CALL in that zone becomes a marker and does not copy the loop zone,
 * which travels once beside the main sequence and is replayed by the car. The
 * loop zone (BOX_LOOP_SLOTS) is walked the same way, and a LOOP_CALL inside it
 * is ignored because a loop cannot call itself. An INVALID slot aborts the
 * build, and a board whose expansion holds no command is empty. */

bool buildProgramFromPieces(const BoxBoardPieces &boardPieces, ProgramPacket &packet,
                            bool &isEmpty);
