/* Validation walk: place each real piece in a slot and sweep it through a
 * time window, then check that every reading decodes to the family the
 * compiled per-slot row expects. The sweep is the point: a piece that passes
 * at one pose can fail at another, and the tune only samples five of them.
 * The table is read, never written */
#include "hwtest.h"
#include "led_strip.h"
#include "piece_decode.h"

/* The walk goes by colour because the operator handles the pieces by colour;
 * the expected value is the family the compiled bands should return */
constexpr uint8_t VALIDATE_TYPE_COUNT = 4;
constexpr uint8_t VALIDATE_PIECES     = 5;
constexpr uint8_t VALIDATE_COUNT      = 20;

static const char *const VALIDATE_HINTS[VALIDATE_TYPE_COUNT] = {
    "green 4mm",  /* FORWARD, the lowest band */
    "yellow 1mm", /* TURN_RIGHT, the weak negative band */
    "red 1mm",    /* LOOP_CALL, the weak positive band */
    "blue 4mm",   /* TURN_LEFT, the highest band */
};

static const uint8_t VALIDATE_TYPES[VALIDATE_TYPE_COUNT] = {
    static_cast<uint8_t>(BoxPieceId::FORWARD),
    static_cast<uint8_t>(BoxPieceId::TURN_RIGHT),
    static_cast<uint8_t>(BoxPieceId::LOOP_CALL),
    static_cast<uint8_t>(BoxPieceId::TURN_LEFT),
};

/* Presence delta and plateau shape: the empty level is measured first, and a
 * piece is present when the reading leaves it by this much. The tune uses the
 * same numbers, so a piece that passes here passes the same detector */
constexpr uint16_t VALIDATE_PRESENT_DELTA = 200;
constexpr uint8_t VALIDATE_STABLE_COUNT   = 6;
constexpr uint16_t VALIDATE_STABLE_SPAN   = 40;
constexpr uint8_t VALIDATE_SETTLE_COUNT   = 3;
constexpr uint16_t VALIDATE_SETTLE_SPAN   = 40;

/* Empty measurement before the twenty pieces: the same two seconds as the
 * tune, after the level settled */
constexpr uint16_t VALIDATE_EMPTY_MS = 2000;

/* One sweep window per piece. Every reading in it must decode to the expected
 * family; min and max are the envelope of the move, so the whole sweep stays
 * covered even though the bench reads about twice a second. Six seconds is
 * roughly a dozen samples, enough to trace a full hand sweep */
constexpr uint32_t VALIDATE_SWEEP_MS = 6000;

/* Verdict hold: a pass stays green, a failure blinks red so it cannot be
 * mistaken for a pass at a glance. The slot summary then holds the same
 * colour before the next slot starts */
constexpr uint32_t VALIDATE_VERDICT_MS   = 1200;
constexpr uint32_t VALIDATE_BLINK_MS     = 200;
constexpr uint32_t VALIDATE_SLOT_HOLD_MS = 1500;

/* Waiting for the piece to leave the slot: amber/purple blinking says "the
 * verdict is recorded, now take the piece out", which a steady green or red
 * does not. The blink is advanced before each acquisition; one acquisition
 * already takes about half a second, so the strip toggles roughly once per
 * reading and the detection itself runs at the bench's maximum rate */
constexpr uint32_t VALIDATE_REMOVE_BLINK_MS = 400;

/* A piece that reads below the presence delta would leave the walk waiting
 * forever with a yellow strip: after this long, say what to check */
constexpr uint32_t VALIDATE_WAIT_HINT_MS = 10000;

enum class ValidatePhase : uint8_t
{
    Empty,
    WaitPiece,
    Settle,
    Sweep,
    Verdict,
    WaitRemove,
    SlotDone,
    Done
};

enum class ValidateResult : uint8_t
{
    None,
    Ok,
    Fail,
    Skip
};

enum class ValidateLed : uint8_t
{
    Off,
    Waiting,
    Remove,
    Good,
    Bad
};

static bool validate_active         = false;
static bool validate_session        = false;
static ValidatePhase validate_phase = ValidatePhase::Done;
static ValidateLed validate_led     = ValidateLed::Off;
static bool validate_led_powered    = false;
static uint8_t validate_slot        = 0;
static uint8_t validate_index       = 0;
static uint8_t validate_next        = 0;
static int8_t validate_back_index   = -1;
/* Where the walk resumes after a jump detour; persisted so a reset in the
 * middle of the detour still comes back to the same place */
static bool validate_return_valid   = false;
static uint8_t validate_return_slot = 0;

/* Current slot, in RAM: a pause keeps it exactly where it stopped */
static ValidateResult validate_piece_result[VALIDATE_COUNT]  = {};
static int16_t validate_piece_min[VALIDATE_COUNT]            = {};
static int16_t validate_piece_max[VALIDATE_COUNT]            = {};
static uint16_t validate_piece_samples[VALIDATE_COUNT]       = {};
static uint16_t validate_piece_bad[VALIDATE_COUNT]           = {};
static uint16_t validate_piece_read_fail[VALIDATE_COUNT]     = {};
static int16_t validate_piece_first_bad[VALIDATE_COUNT]      = {};
static uint8_t validate_piece_first_bad_type[VALIDATE_COUNT] = {};
static bool validate_piece_touched[VALIDATE_COUNT]           = {};

/* Per-slot campaign state: every slot keeps its verdicts and the threshold
 * row it was checked against, so a later table change only clears the
 * families whose band edges moved. 0xFF marks a legacy slot whose per-piece
 * detail was not stored by an older record */
static uint8_t validate_slot_result[GASPETTO_ADC_SLOTS][VALIDATE_COUNT]  = {};
static uint16_t validate_slot_row[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {};
constexpr uint8_t VALIDATE_RESULT_UNKNOWN                                = 0xFF;

/* Finished slots, for the session summary printed at pause and at the end */
static uint8_t validate_slot_ok[GASPETTO_ADC_SLOTS]   = {};
static uint8_t validate_slot_fail[GASPETTO_ADC_SLOTS] = {};
static uint8_t validate_slot_skip[GASPETTO_ADC_SLOTS] = {};
static bool validate_slot_done[GASPETTO_ADC_SLOTS]    = {};

static uint16_t validate_empty_mean    = 0;
static uint16_t validate_empty_min     = 0;
static uint16_t validate_empty_max     = 0;
static uint16_t validate_empty_samples = 0;
static uint32_t validate_empty_sum     = 0;
static uint32_t validate_empty_start   = 0;
static bool validate_empty_open        = false;

static int16_t validate_plateau[VALIDATE_STABLE_COUNT] = {};
static uint8_t validate_plateau_count                  = 0;
static uint8_t validate_plateau_next                   = 0;

static uint32_t validate_sweep_start         = 0;
static int16_t validate_sweep_min            = 0;
static int16_t validate_sweep_max            = 0;
static uint32_t validate_sweep_sum           = 0;
static uint16_t validate_sweep_samples       = 0;
static uint16_t validate_sweep_bad           = 0;
static uint16_t validate_sweep_read_fail     = 0;
static int16_t validate_sweep_first_bad      = 0;
static uint8_t validate_sweep_first_bad_type = 0;
static uint8_t validate_sweep_bad_logged     = 0;

static uint32_t validate_verdict_start   = 0;
static uint32_t validate_verdict_blink   = 0;
static bool validate_verdict_on          = true;
static uint32_t validate_slot_hold_start = 0;
static uint32_t validate_wait_start      = 0;
static bool validate_wait_hinted         = false;
static uint32_t validate_remove_start    = 0;
static uint32_t validate_remove_blink    = 0;
static bool validate_remove_on           = true;

static void validate_start_slot();
static void validate_finish_slot();
static void validate_finish_session();
static void validate_next_slot();
static void validate_advance();
static void validate_clear_piece(uint8_t index);
static void validate_reset_scratch();
static void validate_reset_empty();
static uint8_t validate_band_for_piece(uint8_t piece);
static void validate_store_save(bool sessionValid);
static void validate_sync_current_results();
static void validate_load_slot_results(uint8_t slot);
static void validate_update_next();
static uint8_t validate_first_pending();
static uint8_t validate_next_pending_after(uint8_t index);
static uint8_t validate_affected_types(uint8_t slot, const uint16_t storedRow[GASPETTO_ADC_COLS]);
static void validate_print_affected_types(uint8_t types);

/* ========================================== */
/* Flash record */
/* ========================================== */
/* The validation record lives at the start of its sector; the tune record
 * owns another sector, so neither erase can touch the other. Writing a record
 * erases the whole 128 KB sector and takes about a second, so the walk saves
 * every few pieces instead of every reading: a reset costs at most the last
 * few verdicts. The upload guard in platformio.ini keeps the application
 * below both sectors */
constexpr uint8_t VALIDATE_STORE_MAGIC_A        = 0x56; /* 'V' */
constexpr uint8_t VALIDATE_STORE_MAGIC_B        = 0x52; /* 'R' */
constexpr uint8_t VALIDATE_STORE_VERSION        = 3;
constexpr uint8_t VALIDATE_STORE_VERSION_SECOND = 2;
constexpr uint8_t VALIDATE_STORE_VERSION_FIRST  = 1;
constexpr uint16_t VALIDATE_STORE_ROW_POS       = 10;
constexpr uint16_t VALIDATE_STORE_HEADER        = VALIDATE_STORE_ROW_POS + GASPETTO_ADC_COLS * 2;
constexpr uint16_t VALIDATE_STORE_PIECE_SIZE    = 14;
constexpr uint16_t VALIDATE_STORE_SLOT_SIZE     = 4;
constexpr uint16_t VALIDATE_STORE_PIECES_POS    = VALIDATE_STORE_HEADER;
constexpr uint16_t VALIDATE_STORE_SLOTS_POS =
    VALIDATE_STORE_PIECES_POS + VALIDATE_COUNT * VALIDATE_STORE_PIECE_SIZE;
constexpr uint16_t VALIDATE_STORE_RETURN_POS =
    VALIDATE_STORE_SLOTS_POS + GASPETTO_ADC_SLOTS * VALIDATE_STORE_SLOT_SIZE;
constexpr uint16_t VALIDATE_STORE_SLOT_ROWS_POS = VALIDATE_STORE_RETURN_POS + 2;
constexpr uint16_t VALIDATE_STORE_SLOT_ROW_SIZE = GASPETTO_ADC_COLS * 2;
constexpr uint16_t VALIDATE_STORE_SLOT_RESULTS_POS =
    VALIDATE_STORE_SLOT_ROWS_POS + GASPETTO_ADC_SLOTS * VALIDATE_STORE_SLOT_ROW_SIZE;
constexpr uint16_t VALIDATE_STORE_CHECKSUM_POS =
    VALIDATE_STORE_SLOT_RESULTS_POS + GASPETTO_ADC_SLOTS * VALIDATE_COUNT;
constexpr uint16_t VALIDATE_STORE_TOTAL = VALIDATE_STORE_CHECKSUM_POS + 2;

/* Version 1 had its checksum where the return point now sits, and version 2
 * put it just after the return point. The slot and piece blocks did not move,
 * so older records stay readable and simply lack the per-slot detail */
constexpr uint16_t VALIDATE_STORE_CHECKSUM_POS_FIRST  = VALIDATE_STORE_RETURN_POS;
constexpr uint16_t VALIDATE_STORE_CHECKSUM_POS_SECOND = VALIDATE_STORE_RETURN_POS + 2;

/* The record sits at 0x0807E000 in sector 7, the address the previous store
 * used, so an existing record stays readable. The tune owns sector 6, so the
 * two erases can never overlap */
constexpr uint32_t VALIDATE_STORE_ADDRESS = 0x0807E000UL;
constexpr uint32_t VALIDATE_STORE_SECTOR  = FLASH_SECTOR_7;

/* A flush erases a whole sector, so the walk saves every four verdicts: a
 * reset then costs at most three pieces, and the sector sees about a hundred
 * erases per twenty-slot session instead of four hundred */
constexpr uint8_t VALIDATE_SAVE_EVERY = 4;

static bool validate_store_loaded = false;
static uint8_t validate_unsaved   = 0;

static_assert(VALIDATE_STORE_TOTAL <= STORE_BUFFER_SIZE,
              "the validation record must fit the shared store buffer");

static bool validate_store_phase_valid(ValidatePhase phase)
{
    switch (phase)
    {
    case ValidatePhase::Empty:
    case ValidatePhase::WaitPiece:
    case ValidatePhase::Settle:
    case ValidatePhase::Sweep:
    case ValidatePhase::Verdict:
    case ValidatePhase::WaitRemove:
    case ValidatePhase::SlotDone:
        return true;
    case ValidatePhase::Done:
    default:
        return false;
    }
}

static void validate_store_restore(uint8_t version)
{
    validate_slot = store_get_u8(4);

    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        const uint16_t base =
            static_cast<uint16_t>(VALIDATE_STORE_PIECES_POS + index * VALIDATE_STORE_PIECE_SIZE);
        validate_piece_result[index]         = static_cast<ValidateResult>(store_get_u8(base));
        validate_piece_min[index]            = static_cast<int16_t>(store_get_u16(base + 1));
        validate_piece_max[index]            = static_cast<int16_t>(store_get_u16(base + 3));
        validate_piece_samples[index]        = store_get_u16(base + 5);
        validate_piece_bad[index]            = store_get_u16(base + 7);
        validate_piece_read_fail[index]      = store_get_u16(base + 9);
        validate_piece_first_bad[index]      = static_cast<int16_t>(store_get_u16(base + 11));
        validate_piece_first_bad_type[index] = store_get_u8(base + 13);
        validate_piece_touched[index]        = false;
    }

    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        const uint16_t base =
            static_cast<uint16_t>(VALIDATE_STORE_SLOTS_POS + slot * VALIDATE_STORE_SLOT_SIZE);
        validate_slot_ok[slot]   = store_get_u8(base);
        validate_slot_fail[slot] = store_get_u8(base + 1);
        validate_slot_skip[slot] = store_get_u8(base + 2);
        validate_slot_done[slot] = store_get_u8(base + 3) != 0;
    }

    validate_index      = store_get_u8(5);
    validate_next       = store_get_u8(6);
    validate_phase      = static_cast<ValidatePhase>(store_get_u8(7));
    validate_empty_mean = store_get_u16(8);
    validate_session    = true;
    validate_unsaved    = 0;

    if (version >= VALIDATE_STORE_VERSION)
    {
        for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
        {
            const uint16_t rowBase = static_cast<uint16_t>(VALIDATE_STORE_SLOT_ROWS_POS +
                                                           slot * VALIDATE_STORE_SLOT_ROW_SIZE);
            for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
            {
                validate_slot_row[slot][column] =
                    store_get_u16(static_cast<uint16_t>(rowBase + column * 2));
            }
            const uint16_t resultBase =
                static_cast<uint16_t>(VALIDATE_STORE_SLOT_RESULTS_POS + slot * VALIDATE_COUNT);
            for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
            {
                validate_slot_result[slot][index] = store_get_u8(resultBase + index);
            }
        }
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            validate_slot_result[validate_slot][index] =
                static_cast<uint8_t>(validate_piece_result[index]);
        }
        return;
    }

    /* Older records only kept per-piece detail for the slot in progress */
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            validate_slot_row[slot][column] = GASPETTO_ADC_SLOT_THRESHOLDS[slot][column];
            if (slot == validate_slot)
            {
                validate_slot_row[slot][column] =
                    store_get_u16(static_cast<uint16_t>(VALIDATE_STORE_ROW_POS + column * 2));
            }
        }
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            if (slot == validate_slot)
            {
                validate_slot_result[slot][index] =
                    static_cast<uint8_t>(validate_piece_result[index]);
            }
            else
            {
                validate_slot_result[slot][index] = validate_slot_done[slot] ?
                                                        VALIDATE_RESULT_UNKNOWN :
                                                        static_cast<uint8_t>(ValidateResult::None);
            }
        }
    }
}

static uint8_t validate_affected_types(uint8_t slot, const uint16_t storedRow[GASPETTO_ADC_COLS])
{
    uint8_t types = 0;

    for (uint8_t type = 0; type < VALIDATE_TYPE_COUNT; ++type)
    {
        const uint8_t band          = validate_band_for_piece(VALIDATE_TYPES[type]);
        const uint16_t compiledLow  = (band == 0U) ? GASPETTO_ADC_SLOT_FLOOR :
                                                     GASPETTO_ADC_SLOT_THRESHOLDS[slot][band - 1U];
        const uint16_t compiledHigh = (band == 4U) ? GASPETTO_ADC_SLOT_MAX :
                                                     GASPETTO_ADC_SLOT_THRESHOLDS[slot][band];
        const uint16_t storedLow    = (band == 0U) ? GASPETTO_ADC_SLOT_FLOOR : storedRow[band - 1U];
        const uint16_t storedHigh   = (band == 4U) ? GASPETTO_ADC_SLOT_MAX : storedRow[band];
        if ((compiledLow != storedLow) || (compiledHigh != storedHigh))
        {
            types |= static_cast<uint8_t>(1U << type);
        }
    }
    return types;
}

static void validate_print_affected_types(uint8_t types)
{
    bool first = true;
    for (uint8_t type = 0; type < VALIDATE_TYPE_COUNT; ++type)
    {
        if ((types & static_cast<uint8_t>(1U << type)) == 0)
        {
            continue;
        }
        if (!first)
        {
            Serial.print(", ");
        }
        Serial.print(VALIDATE_HINTS[type]);
        first = false;
    }
}

/* Clear only the piece families whose band edges moved; a slot migrated from
 * an older record has no per-piece detail, so any change clears all of it */
static bool validate_clear_affected_pieces(uint8_t slot, uint8_t types, bool &clearedAll)
{
    bool changed = false;
    bool unknown = false;
    clearedAll   = false;

    for (uint8_t type = 0; type < VALIDATE_TYPE_COUNT; ++type)
    {
        if ((types & static_cast<uint8_t>(1U << type)) == 0)
        {
            continue;
        }
        for (uint8_t piece = 0; piece < VALIDATE_PIECES; ++piece)
        {
            const uint8_t index = static_cast<uint8_t>(type * VALIDATE_PIECES + piece);
            if (validate_slot_result[slot][index] == VALIDATE_RESULT_UNKNOWN)
            {
                unknown = true;
            }
        }
    }

    if (unknown)
    {
        clearedAll = true;
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            if (validate_slot_result[slot][index] != VALIDATE_RESULT_UNKNOWN &&
                validate_slot_result[slot][index] != static_cast<uint8_t>(ValidateResult::None))
            {
                changed = true;
            }
            if (slot == validate_slot)
            {
                validate_clear_piece(index);
            }
            else
            {
                validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
            }
        }
        return true;
    }

    for (uint8_t type = 0; type < VALIDATE_TYPE_COUNT; ++type)
    {
        if ((types & static_cast<uint8_t>(1U << type)) == 0)
        {
            continue;
        }
        for (uint8_t piece = 0; piece < VALIDATE_PIECES; ++piece)
        {
            const uint8_t index = static_cast<uint8_t>(type * VALIDATE_PIECES + piece);
            if (validate_slot_result[slot][index] == static_cast<uint8_t>(ValidateResult::None))
            {
                continue;
            }
            changed = true;
            if (slot == validate_slot)
            {
                validate_clear_piece(index);
            }
            else
            {
                validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
            }
        }
    }
    return changed;
}

/* Load the record once, before a session exists in this power cycle. A record
 * from an old firmware, a blank sector or a torn flush is ignored, and a live
 * session is never overwritten by the flash copy */
static void validate_store_load()
{
    if (validate_store_loaded)
    {
        return;
    }
    validate_store_loaded = true;
    store_flash_load(VALIDATE_STORE_ADDRESS, VALIDATE_STORE_TOTAL);

    if (validate_session || validate_active)
    {
        return;
    }
    const uint8_t version = store_get_u8(2);
    if ((store_get_u8(0) != VALIDATE_STORE_MAGIC_A) ||
        (store_get_u8(1) != VALIDATE_STORE_MAGIC_B) ||
        ((version != VALIDATE_STORE_VERSION_FIRST) && (version != VALIDATE_STORE_VERSION_SECOND) &&
         (version != VALIDATE_STORE_VERSION)) ||
        (store_get_u8(3) == 0))
    {
        return;
    }

    bool returnValid   = false;
    uint8_t returnSlot = 0;
    if (version == VALIDATE_STORE_VERSION_FIRST)
    {
        /* Version 1 stored the checksum where the return point now sits */
        if (store_checksum(VALIDATE_STORE_CHECKSUM_POS_FIRST) !=
            store_get_u16(VALIDATE_STORE_CHECKSUM_POS_FIRST))
        {
            Serial.println("   flash record checksum bad, ignored");
            return;
        }
    }
    else
    {
        const uint16_t checksumPos = (version == VALIDATE_STORE_VERSION_SECOND) ?
                                         VALIDATE_STORE_CHECKSUM_POS_SECOND :
                                         VALIDATE_STORE_CHECKSUM_POS;
        if (store_checksum(checksumPos) != store_get_u16(checksumPos))
        {
            Serial.println("   flash record checksum bad, ignored");
            return;
        }
        returnValid = store_get_u8(VALIDATE_STORE_RETURN_POS) != 0;
        returnSlot  = store_get_u8(static_cast<uint16_t>(VALIDATE_STORE_RETURN_POS + 1));
        if (returnValid && (returnSlot >= GASPETTO_ADC_SLOTS))
        {
            Serial.println("   flash record invalid, ignored");
            return;
        }
    }

    const uint8_t slot        = store_get_u8(4);
    const uint8_t index       = store_get_u8(5);
    const uint8_t next        = store_get_u8(6);
    const ValidatePhase phase = static_cast<ValidatePhase>(store_get_u8(7));
    if ((slot >= GASPETTO_ADC_SLOTS) || (index >= VALIDATE_COUNT) || (next < 1) ||
        (next > VALIDATE_COUNT) || !validate_store_phase_valid(phase))
    {
        Serial.println("   flash record invalid, ignored");
        return;
    }

    validate_store_restore(version);
    validate_return_valid = returnValid;
    validate_return_slot  = returnSlot;

    /* Compare every slot against the compiled table: an old threshold row
     * only invalidates the families whose band edges moved, so the others
     * keep their saved verdicts */
    bool saveNeeded        = false;
    bool currentCleared    = false;
    bool currentWasDone    = false;
    bool currentClearedAll = false;
    bool currentNotice     = false;
    uint8_t currentTypes   = 0;
    for (uint8_t slotIndex = 0; slotIndex < GASPETTO_ADC_SLOTS; ++slotIndex)
    {
        const uint8_t types = validate_affected_types(slotIndex, validate_slot_row[slotIndex]);
        if (types == 0)
        {
            continue;
        }
        saveNeeded = true;
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            validate_slot_row[slotIndex][column] = GASPETTO_ADC_SLOT_THRESHOLDS[slotIndex][column];
        }

        bool clearedAll    = false;
        const bool cleared = validate_clear_affected_pieces(slotIndex, types, clearedAll);
        const bool wasDone = validate_slot_done[slotIndex];
        if (cleared || wasDone)
        {
            validate_slot_done[slotIndex] = false;
            validate_slot_ok[slotIndex]   = 0;
            validate_slot_fail[slotIndex] = 0;
            validate_slot_skip[slotIndex] = 0;
        }
        if (slotIndex == validate_slot)
        {
            currentCleared    = cleared;
            currentWasDone    = wasDone;
            currentClearedAll = clearedAll;
            currentNotice     = true;
            currentTypes      = types;
            continue;
        }
        if (!cleared && !wasDone)
        {
            continue;
        }
        Serial.print("   slot ");
        Serial.print(static_cast<int>(slotIndex) + 1);
        Serial.print(" row changed: revalidate ");
        validate_print_affected_types(types);
        if (clearedAll)
        {
            Serial.println(" (no per-piece detail in the old record)");
        }
        else
        {
            Serial.println(", other pieces are kept");
        }
    }

    if (currentNotice)
    {
        Serial.print("   slot ");
        Serial.print(static_cast<int>(validate_slot) + 1);
        Serial.print(" row changed: revalidate ");
        validate_print_affected_types(currentTypes);
        if (currentClearedAll)
        {
            Serial.println(" (no per-piece detail in the old record)");
        }
        else if (currentCleared || currentWasDone)
        {
            Serial.println(", other pieces are kept");
        }
        else
        {
            Serial.println(" (affected pieces already pending)");
        }
    }

    if (currentCleared || currentWasDone)
    {
        validate_return_valid      = false;
        validate_return_slot       = 0;
        const uint8_t firstPending = validate_first_pending();
        if (firstPending < VALIDATE_COUNT)
        {
            if (validate_phase == ValidatePhase::Empty && !currentWasDone &&
                firstPending == validate_index)
            {
                /* still waiting for the same first piece, no rewind needed */
            }
            else
            {
                validate_index = firstPending;
                validate_update_next();
                validate_phase = ValidatePhase::WaitPiece;
            }
        }
    }

    if (saveNeeded)
    {
        validate_store_save(true);
    }
}

static void validate_store_save(bool sessionValid)
{
    if (!sessionValid)
    {
        /* Clearing is a sector erase, the same call the tune uses: no stale
         * record is left behind, and a blank sector is ignored by the load */
        if (store_flash_erase(VALIDATE_STORE_SECTOR))
        {
            Serial.println("   [flash cleared]");
        }
        else
        {
            Serial.println("   [flash] validate erase failed");
        }
        validate_unsaved = 0;
        return;
    }

    validate_sync_current_results();
    store_reset();

    store_put_u8(0, VALIDATE_STORE_MAGIC_A);
    store_put_u8(1, VALIDATE_STORE_MAGIC_B);
    store_put_u8(2, VALIDATE_STORE_VERSION);
    store_put_u8(3, sessionValid ? 1 : 0);
    store_put_u8(4, validate_slot);
    store_put_u8(5, validate_index);
    store_put_u8(6, validate_next);
    store_put_u8(7, static_cast<uint8_t>(validate_phase));
    store_put_u16(8, validate_empty_mean);
    for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
    {
        const uint16_t threshold = validate_slot < GASPETTO_ADC_SLOTS ?
                                       GASPETTO_ADC_SLOT_THRESHOLDS[validate_slot][column] :
                                       0;
        store_put_u16(static_cast<uint16_t>(VALIDATE_STORE_ROW_POS + column * 2), threshold);
    }

    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        const uint16_t base =
            static_cast<uint16_t>(VALIDATE_STORE_PIECES_POS + index * VALIDATE_STORE_PIECE_SIZE);
        store_put_u8(base, static_cast<uint8_t>(validate_piece_result[index]));
        store_put_u16(base + 1, static_cast<uint16_t>(validate_piece_min[index]));
        store_put_u16(base + 3, static_cast<uint16_t>(validate_piece_max[index]));
        store_put_u16(base + 5, validate_piece_samples[index]);
        store_put_u16(base + 7, validate_piece_bad[index]);
        store_put_u16(base + 9, validate_piece_read_fail[index]);
        store_put_u16(base + 11, static_cast<uint16_t>(validate_piece_first_bad[index]));
        store_put_u8(base + 13, validate_piece_first_bad_type[index]);
    }

    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        const uint16_t base =
            static_cast<uint16_t>(VALIDATE_STORE_SLOTS_POS + slot * VALIDATE_STORE_SLOT_SIZE);
        store_put_u8(base, validate_slot_ok[slot]);
        store_put_u8(base + 1, validate_slot_fail[slot]);
        store_put_u8(base + 2, validate_slot_skip[slot]);
        store_put_u8(base + 3, validate_slot_done[slot] ? 1 : 0);

        const uint16_t rowBase = static_cast<uint16_t>(VALIDATE_STORE_SLOT_ROWS_POS +
                                                       slot * VALIDATE_STORE_SLOT_ROW_SIZE);
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            store_put_u16(static_cast<uint16_t>(rowBase + column * 2),
                          GASPETTO_ADC_SLOT_THRESHOLDS[slot][column]);
        }
        const uint16_t resultBase =
            static_cast<uint16_t>(VALIDATE_STORE_SLOT_RESULTS_POS + slot * VALIDATE_COUNT);
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            store_put_u8(resultBase + index, validate_slot_result[slot][index]);
        }
    }

    store_put_u8(VALIDATE_STORE_RETURN_POS, validate_return_valid ? 1 : 0);
    store_put_u8(static_cast<uint16_t>(VALIDATE_STORE_RETURN_POS + 1), validate_return_slot);
    store_put_u16(VALIDATE_STORE_CHECKSUM_POS, store_checksum(VALIDATE_STORE_CHECKSUM_POS));
    const bool written =
        store_flash_save(VALIDATE_STORE_ADDRESS, VALIDATE_STORE_SECTOR, VALIDATE_STORE_TOTAL);
    validate_unsaved = 0;
    Serial.println(written ? "   [flash saved]" : "   [flash] validate save failed");
}

static int32_t validate_gap(int32_t left, int32_t right)
{
    return left > right ? left - right : right - left;
}

static bool validate_read_slot(uint8_t slot, int16_t &mean)
{
    const AdsTestEntry &entry = ADS_TESTS[slot / 4];
    const uint8_t channel     = static_cast<uint8_t>(slot % 4);

    if (ads_read_single_ended_mean(&entry, channel, mean))
    {
        return mean >= 0;
    }
    ads_recover_module(&entry);
    if (!ads_read_single_ended_mean(&entry, channel, mean))
    {
        return false;
    }
    return mean >= 0;
}

static void validate_plateau_reset()
{
    validate_plateau_count = 0;
    validate_plateau_next  = 0;
}

static void validate_plateau_add(int16_t mean)
{
    validate_plateau[validate_plateau_next] = mean;
    validate_plateau_next =
        static_cast<uint8_t>((validate_plateau_next + 1) % VALIDATE_STABLE_COUNT);
    if (validate_plateau_count < VALIDATE_STABLE_COUNT)
    {
        ++validate_plateau_count;
    }
}

/* Span of the newest count samples only: the empty level waits for the full
 * window, a placed piece waits for the shorter settle one */
static bool validate_plateau_stable(uint8_t count, uint16_t span)
{
    if (validate_plateau_count < count)
    {
        return false;
    }

    const uint8_t start = static_cast<uint8_t>(
        (validate_plateau_next + VALIDATE_STABLE_COUNT - count) % VALIDATE_STABLE_COUNT);
    int16_t lowest  = validate_plateau[start];
    int16_t highest = validate_plateau[start];
    for (uint8_t offset = 1; offset < count; ++offset)
    {
        const uint8_t index = static_cast<uint8_t>((start + offset) % VALIDATE_STABLE_COUNT);
        lowest              = validate_plateau[index] < lowest ? validate_plateau[index] : lowest;
        highest             = validate_plateau[index] > highest ? validate_plateau[index] : highest;
    }
    return static_cast<uint16_t>(highest - lowest) <= span;
}

static void validate_led_color(ValidateLed state)
{
    switch (state)
    {
    case ValidateLed::Waiting:
        led_strip_fill(LedColors::AMBER);
        break;
    case ValidateLed::Remove:
        /* Purple: the verdict is recorded, take the piece out */
        led_strip_fill(LedColors::MAGENTA);
        break;
    case ValidateLed::Good:
        led_strip_fill(LedColors::GREEN_BRIGHT);
        break;
    case ValidateLed::Bad:
        led_strip_fill(LedColors::RED);
        break;
    case ValidateLed::Off:
    default:
        led_strip_fill(LedColors::OFF);
        break;
    }
    led_strip_show();
}

static void validate_led_power_on()
{
    if (validate_led_powered)
    {
        return;
    }
    /* Calibration rests with the 5V LED rail off, and an APA106 ignores every
     * frame while unpowered: raise it once for the session, after the settle
     * time the strip needs */
    digitalWrite(PIN_MOSFET_5V_LEDS, LOW);
    delay(RAIL_SETTLE_DELAY_MS);
    validate_led_powered = true;
}

static void validate_led_set(ValidateLed state)
{
    if (state == validate_led)
    {
        return;
    }
    validate_led = state;

    if (state == ValidateLed::Off)
    {
        led_strip_fill(LedColors::OFF);
        led_strip_show();
        digitalWrite(PIN_MOSFET_5V_LEDS, HIGH);
        validate_led_powered = false;
        return;
    }

    validate_led_power_on();
    validate_led_color(state);
}

static bool validate_is_present(int16_t mean)
{
    if (validate_empty_mean == 0)
    {
        return false;
    }
    return validate_gap(mean, static_cast<int32_t>(validate_empty_mean)) >=
           static_cast<int32_t>(VALIDATE_PRESENT_DELTA);
}

/* The board warms over a session and the empty level drifts by a few tens of
 * counts per slot: follow it while the slot is known empty, so the presence
 * test keeps its margin without touching the decode table */
static void validate_track_empty(int16_t mean)
{
    if (validate_empty_mean == 0)
    {
        validate_empty_mean = static_cast<uint16_t>(mean);
        return;
    }
    validate_empty_mean = static_cast<uint16_t>(
        (static_cast<int32_t>(validate_empty_mean) * 3 + static_cast<int32_t>(mean)) / 4);
}

static const char *validate_result_name(ValidateResult result)
{
    switch (result)
    {
    case ValidateResult::Ok:
        return "OK";
    case ValidateResult::Fail:
        return "FAIL";
    case ValidateResult::Skip:
        return "SKIP";
    case ValidateResult::None:
    default:
        return "--";
    }
}

static void validate_print_padded(const char *text, uint8_t width)
{
    uint8_t length = 0;
    while (text[length] != '\0')
    {
        ++length;
    }
    Serial.print(text);
    while (length < width)
    {
        Serial.print(' ');
        ++length;
    }
}

/* One line per colour with the five piece slots, the same grid the slot
 * summary uses: -- is a piece not reached yet, OK, FAIL and SKIP are the
 * recorded results */
static void validate_print_slot_grid()
{
    for (uint8_t type = 0; type < VALIDATE_TYPE_COUNT; ++type)
    {
        Serial.print("   ");
        validate_print_padded(VALIDATE_HINTS[type], 10);
        Serial.print(':');
        for (uint8_t piece = 0; piece < VALIDATE_PIECES; ++piece)
        {
            Serial.print(' ');
            Serial.print(
                validate_result_name(validate_piece_result[type * VALIDATE_PIECES + piece]));
        }
        Serial.println();
    }
}

static uint8_t validate_band_for_piece(uint8_t piece)
{
    for (uint8_t band = 0; band < 5; ++band)
    {
        if (static_cast<uint8_t>(BAND_TO_PIECE[band]) == piece)
        {
            return band;
        }
    }
    return 0xFF;
}

static void validate_print_slot_header()
{
    Serial.print("\n--- VALIDATE slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.println(" ---");
    Serial.print("   row=[");
    for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
    {
        if (column > 0)
        {
            Serial.print(' ');
        }
        Serial.print(GASPETTO_ADC_SLOT_THRESHOLDS[validate_slot][column]);
    }
    Serial.println("]");
    Serial.println("   leave the slot empty, holding still (2 s)");
}

static void validate_print_piece_prompt()
{
    const uint8_t type  = static_cast<uint8_t>(validate_index / VALIDATE_PIECES);
    const uint8_t piece = static_cast<uint8_t>(validate_index % VALIDATE_PIECES);

    Serial.print("   slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.print(": place ");
    Serial.print(VALIDATE_HINTS[type]);
    Serial.print(" piece ");
    Serial.print(static_cast<int>(piece) + 1);
    Serial.println("/5, hold still");
}

/* Enter the wait for a piece and restart the no-detection hint clock */
static void validate_enter_wait()
{
    validate_phase       = ValidatePhase::WaitPiece;
    validate_wait_start  = millis();
    validate_wait_hinted = false;
    validate_plateau_reset();
    validate_led_set(ValidateLed::Waiting);
    validate_print_piece_prompt();
}

/* Compact list of the slots that still have no result: 5-16, 18-20. The
 * slot in progress is shown apart and left out here */
static void validate_print_remaining()
{
    bool any         = false;
    uint8_t runStart = 0xFF;
    uint8_t runEnd   = 0;

    Serial.print("   remaining: ");
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        const bool missing = !validate_slot_done[slot] && (slot != validate_slot);
        if (missing)
        {
            if (runStart == 0xFF)
            {
                runStart = slot;
            }
            runEnd = slot;
            continue;
        }
        if (runStart != 0xFF)
        {
            if (any)
            {
                Serial.print(", ");
            }
            any = true;
            Serial.print(static_cast<int>(runStart) + 1);
            if (runEnd != runStart)
            {
                Serial.print('-');
                Serial.print(static_cast<int>(runEnd) + 1);
            }
            runStart = 0xFF;
        }
    }
    if (runStart != 0xFF)
    {
        if (any)
        {
            Serial.print(", ");
        }
        any = true;
        Serial.print(static_cast<int>(runStart) + 1);
        if (runEnd != runStart)
        {
            Serial.print('-');
            Serial.print(static_cast<int>(runEnd) + 1);
        }
    }
    if (!any)
    {
        Serial.print("none");
    }
    Serial.println();
}

/* What has been validated so far: the finished slots with their counts, the
 * grid of the slot in progress, the running total and the slots left. Printed
 * on demand, on pause, on resume and at the end */
static void validate_print_report()
{
    uint16_t totalOk   = 0;
    uint16_t totalFail = 0;
    uint16_t totalSkip = 0;
    bool anyDone       = false;

    Serial.println("--- VALIDATION SUMMARY ---");
    if (!validate_session)
    {
        Serial.println("   no stored validation");
        return;
    }

    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        if (!validate_slot_done[slot])
        {
            continue;
        }
        anyDone = true;
        Serial.print("   slot ");
        Serial.print(static_cast<int>(slot) + 1);
        Serial.print(": ");
        Serial.print(validate_slot_ok[slot]);
        Serial.print('/');
        Serial.print(VALIDATE_COUNT);
        Serial.print(" OK");
        if (validate_slot_fail[slot] > 0)
        {
            Serial.print(", ");
            Serial.print(validate_slot_fail[slot]);
            Serial.print(" fail");
        }
        if (validate_slot_skip[slot] > 0)
        {
            Serial.print(", ");
            Serial.print(validate_slot_skip[slot]);
            Serial.print(" skip");
        }
        Serial.println();
        totalOk += validate_slot_ok[slot];
        totalFail += validate_slot_fail[slot];
        totalSkip += validate_slot_skip[slot];
    }

    if (!anyDone)
    {
        Serial.println("   no slot finished yet");
    }
    else
    {
        Serial.print("   total: ");
        Serial.print(totalOk);
        Serial.print(" OK, ");
        Serial.print(totalFail);
        Serial.print(" fail, ");
        Serial.print(totalSkip);
        Serial.println(" skip");
    }

    if (validate_session && (validate_slot < GASPETTO_ADC_SLOTS) &&
        !validate_slot_done[validate_slot])
    {
        Serial.print("   slot ");
        Serial.print(static_cast<int>(validate_slot) + 1);
        Serial.println(" (current):");
        validate_print_slot_grid();
    }

    validate_print_remaining();

    if (validate_return_valid)
    {
        Serial.print("   detour: back to slot ");
        Serial.print(static_cast<int>(validate_return_slot) + 1);
        Serial.println(" after this one");
    }
}

static uint8_t validate_first_pending()
{
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        if (validate_piece_result[index] == ValidateResult::None)
        {
            return index;
        }
    }
    return VALIDATE_COUNT;
}

static uint8_t validate_next_pending_after(uint8_t index)
{
    for (uint8_t next = static_cast<uint8_t>(index + 1); next < VALIDATE_COUNT; ++next)
    {
        if (validate_piece_result[next] == ValidateResult::None)
        {
            return next;
        }
    }
    return VALIDATE_COUNT;
}

static void validate_update_next()
{
    validate_next = validate_next_pending_after(validate_index);
}

static void validate_sync_current_results()
{
    if (validate_slot >= GASPETTO_ADC_SLOTS)
    {
        return;
    }
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        validate_slot_result[validate_slot][index] =
            static_cast<uint8_t>(validate_piece_result[index]);
    }
}

/* Load the saved verdicts of one slot into the working arrays. Detailed stats
 * only exist for the slot that was in progress; preserved pieces from other
 * slots keep their verdict but start with empty statistics */
static void validate_load_slot_results(uint8_t slot)
{
    validate_slot = slot;
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        const uint8_t saved                  = validate_slot_result[slot][index];
        validate_piece_result[index]         = (saved == VALIDATE_RESULT_UNKNOWN) ?
                                                   ValidateResult::None :
                                                   static_cast<ValidateResult>(saved);
        validate_piece_min[index]            = 0;
        validate_piece_max[index]            = 0;
        validate_piece_samples[index]        = 0;
        validate_piece_bad[index]            = 0;
        validate_piece_read_fail[index]      = 0;
        validate_piece_first_bad[index]      = 0;
        validate_piece_first_bad_type[index] = 0;
        validate_piece_touched[index]        = false;
    }
}

static bool validate_slot_has_preserved_results(uint8_t slot)
{
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        const uint8_t result = validate_slot_result[slot][index];
        if ((result != static_cast<uint8_t>(ValidateResult::None)) &&
            (result != VALIDATE_RESULT_UNKNOWN))
        {
            return true;
        }
    }
    return false;
}

/* Clear one piece slot of the current slot */
static void validate_clear_piece(uint8_t index)
{
    validate_piece_result[index]         = ValidateResult::None;
    validate_piece_min[index]            = 0;
    validate_piece_max[index]            = 0;
    validate_piece_samples[index]        = 0;
    validate_piece_bad[index]            = 0;
    validate_piece_read_fail[index]      = 0;
    validate_piece_first_bad[index]      = 0;
    validate_piece_first_bad_type[index] = 0;
    validate_piece_touched[index]        = false;
    if (validate_slot < GASPETTO_ADC_SLOTS)
    {
        validate_slot_result[validate_slot][index] = static_cast<uint8_t>(ValidateResult::None);
    }
}

/* Clear the twenty piece slots of the current slot: used when a slot starts
 * or when the operator forgets the slot in progress */
static void validate_reset_scratch()
{
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        validate_clear_piece(index);
    }
}

/* Forget the empty level and the plateau of the current slot: the empty
 * measurement starts over, which is what a fresh slot and a forgotten slot
 * both need */
static void validate_reset_empty()
{
    validate_empty_mean    = 0;
    validate_empty_min     = 0;
    validate_empty_max     = 0;
    validate_empty_samples = 0;
    validate_empty_sum     = 0;
    validate_empty_start   = 0;
    validate_empty_open    = false;
    validate_plateau_reset();
}

/* Wipe the whole campaign: every slot loses its stored result. Used when a
 * session ends or when the operator forgets everything; a new entry point
 * keeps the campaign alive instead */
static void validate_clear_campaign()
{
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        validate_slot_ok[slot]   = 0;
        validate_slot_fail[slot] = 0;
        validate_slot_skip[slot] = 0;
        validate_slot_done[slot] = false;
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
        }
    }
    validate_return_valid = false;
    validate_return_slot  = 0;
    validate_reset_scratch();
    validate_reset_empty();
}

static void validate_start_slot()
{
    /* A slot without a row would decode INVALID for every piece: skip it and
     * say why instead of walking twenty guaranteed failures */
    for (;;)
    {
        if (validate_slot >= GASPETTO_ADC_SLOTS)
        {
            validate_finish_session();
            return;
        }
        if (piece_slot_calibrated(validate_slot))
        {
            break;
        }
        Serial.print("   slot ");
        Serial.print(static_cast<int>(validate_slot) + 1);
        Serial.println(": row not calibrated, skipped");
        ++validate_slot;
    }

    validate_load_slot_results(validate_slot);
    validate_reset_empty();
    validate_back_index = -1;

    validate_index = validate_first_pending();
    if (validate_index >= VALIDATE_COUNT)
    {
        validate_finish_slot();
        return;
    }
    validate_update_next();

    validate_phase = ValidatePhase::Empty;
    validate_led_set(ValidateLed::Waiting);
    validate_print_slot_header();
}

static void validate_next_slot()
{
    if (validate_return_valid)
    {
        const uint8_t returnSlot = validate_return_slot;
        validate_return_valid    = false;
        validate_return_slot     = 0;
        validate_slot            = returnSlot;
        Serial.print("   detour done: back to slot ");
        Serial.println(static_cast<int>(returnSlot) + 1);
        validate_start_slot();
        if (validate_session)
        {
            validate_store_save(true);
        }
        return;
    }

    if ((validate_slot + 1) >= GASPETTO_ADC_SLOTS)
    {
        validate_finish_session();
        return;
    }

    /* The campaign may have holes after a detour: continue with the first
     * slot that still has no result instead of re-validating a done one */
    for (uint8_t next = static_cast<uint8_t>(validate_slot + 1); next < GASPETTO_ADC_SLOTS; ++next)
    {
        if (!validate_slot_done[next])
        {
            validate_slot = next;
            validate_start_slot();
            return;
        }
    }
    validate_finish_session();
}

static void validate_finish_session()
{
    validate_print_report();
    validate_active  = false;
    validate_session = false;
    validate_phase   = ValidatePhase::Done;
    validate_led_set(ValidateLed::Off);
    validate_clear_campaign();
    validate_store_save(false);
    Serial.println("   validation complete");
}

static void validate_finish_slot()
{
    uint8_t ok   = 0;
    uint8_t fail = 0;
    uint8_t skip = 0;

    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        switch (validate_piece_result[index])
        {
        case ValidateResult::Ok:
            ++ok;
            break;
        case ValidateResult::Fail:
            ++fail;
            break;
        case ValidateResult::Skip:
            ++skip;
            break;
        case ValidateResult::None:
        default:
            ++fail;
            break;
        }
    }

    validate_sync_current_results();
    validate_slot_ok[validate_slot]   = ok;
    validate_slot_fail[validate_slot] = fail;
    validate_slot_skip[validate_slot] = skip;
    validate_slot_done[validate_slot] = true;

    Serial.print("\n--- VALIDATE, slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.println(" ---");
    validate_print_slot_grid();

    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        if (validate_piece_result[index] != ValidateResult::Fail)
        {
            continue;
        }
        const uint8_t type     = static_cast<uint8_t>(index / VALIDATE_PIECES);
        const uint8_t expected = VALIDATE_TYPES[type];
        const uint8_t band     = validate_band_for_piece(expected);

        Serial.print("   fail ");
        Serial.print(VALIDATE_HINTS[type]);
        Serial.print(' ');
        Serial.print(static_cast<int>(index % VALIDATE_PIECES) + 1);
        Serial.print("/5: raw ");
        Serial.print(validate_piece_min[index]);
        Serial.print("..");
        Serial.print(validate_piece_max[index]);
        Serial.print(" band ");
        Serial.print(piece_band_low(validate_slot, band));
        Serial.print("..");
        Serial.print(piece_band_high(validate_slot, band));
        if (validate_piece_bad[index] > 0)
        {
            Serial.print(", ");
            Serial.print(validate_piece_bad[index]);
            Serial.print('/');
            Serial.print(validate_piece_samples[index]);
            Serial.print(" out, first ");
            Serial.print(validate_piece_first_bad[index]);
            Serial.print(" -> ");
            Serial.print(scan_label_name(validate_piece_first_bad_type[index]));
        }
        if (validate_piece_read_fail[index] > 0)
        {
            Serial.print(", ");
            Serial.print(validate_piece_read_fail[index]);
            Serial.print(" read fail");
        }
        Serial.println();
    }

    Serial.print("   slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.print(": ");
    Serial.print(ok);
    Serial.print('/');
    Serial.print(VALIDATE_COUNT);
    Serial.print(" OK");
    if (fail > 0)
    {
        Serial.print(", ");
        Serial.print(fail);
        Serial.print(" fail");
    }
    if (skip > 0)
    {
        Serial.print(", ");
        Serial.print(skip);
        Serial.print(" skip");
    }
    Serial.println();

    validate_phase = ValidatePhase::SlotDone;
    validate_led_set(fail == 0 ? ValidateLed::Good : ValidateLed::Bad);
    validate_store_save(true);
    validate_slot_hold_start = millis();
}

static void validate_advance()
{
    if (validate_back_index >= 0)
    {
        validate_index      = static_cast<uint8_t>(validate_back_index);
        validate_back_index = -1;
        validate_update_next();
        validate_enter_wait();
        return;
    }

    const uint8_t next = validate_next_pending_after(validate_index);
    if (next >= VALIDATE_COUNT)
    {
        validate_finish_slot();
        return;
    }

    validate_index = next;
    validate_update_next();
    validate_enter_wait();
}

static void validate_open_sweep()
{
    validate_sweep_start          = millis();
    validate_sweep_min            = 0;
    validate_sweep_max            = 0;
    validate_sweep_sum            = 0;
    validate_sweep_samples        = 0;
    validate_sweep_bad            = 0;
    validate_sweep_read_fail      = 0;
    validate_sweep_first_bad      = 0;
    validate_sweep_first_bad_type = 0;
    validate_sweep_bad_logged     = 0;
    validate_phase                = ValidatePhase::Sweep;
    validate_led_set(ValidateLed::Good);

    Serial.print("   sweep ");
    Serial.print(static_cast<int>(VALIDATE_SWEEP_MS / 1000));
    Serial.println(" s: move the piece over the whole slot, all directions");
}

static void validate_sweep_sample(int16_t mean)
{
    const uint8_t type     = static_cast<uint8_t>(validate_index / VALIDATE_PIECES);
    const uint8_t expected = VALIDATE_TYPES[type];
    const uint8_t decoded  = static_cast<uint8_t>(piece_decode(validate_slot, mean));

    if (validate_sweep_samples == 0)
    {
        validate_sweep_min = mean;
        validate_sweep_max = mean;
    }
    else
    {
        validate_sweep_min = mean < validate_sweep_min ? mean : validate_sweep_min;
        validate_sweep_max = mean > validate_sweep_max ? mean : validate_sweep_max;
    }
    validate_sweep_sum += static_cast<uint32_t>(mean);
    ++validate_sweep_samples;

    if (decoded == expected)
    {
        validate_led_set(ValidateLed::Good);
        return;
    }

    if (validate_sweep_bad == 0)
    {
        validate_sweep_first_bad      = mean;
        validate_sweep_first_bad_type = decoded;
    }
    ++validate_sweep_bad;
    validate_led_set(ValidateLed::Bad);

    /* Log the first few excursions only: a badly tuned row can cross a edge
     * on most samples and the console must stay readable */
    if (validate_sweep_bad_logged < 3)
    {
        ++validate_sweep_bad_logged;
        Serial.print("   out of band: raw=");
        Serial.print(mean);
        Serial.print(" -> ");
        Serial.print(scan_label_name(static_cast<int>(decoded)));
        Serial.print(", expected ");
        Serial.println(scan_label_name(static_cast<int>(expected)));
    }
}

static void validate_finalize_piece()
{
    const uint8_t type     = static_cast<uint8_t>(validate_index / VALIDATE_PIECES);
    const uint8_t piece    = static_cast<uint8_t>(validate_index % VALIDATE_PIECES);
    const uint8_t expected = VALIDATE_TYPES[type];
    const uint8_t band     = validate_band_for_piece(expected);

    validate_piece_min[validate_index]            = validate_sweep_min;
    validate_piece_max[validate_index]            = validate_sweep_max;
    validate_piece_samples[validate_index]        = validate_sweep_samples;
    validate_piece_bad[validate_index]            = validate_sweep_bad;
    validate_piece_read_fail[validate_index]      = validate_sweep_read_fail;
    validate_piece_first_bad[validate_index]      = validate_sweep_first_bad;
    validate_piece_first_bad_type[validate_index] = validate_sweep_first_bad_type;

    if ((validate_sweep_samples == 0) || (validate_sweep_bad > 0))
    {
        validate_piece_result[validate_index] = ValidateResult::Fail;
    }
    else
    {
        validate_piece_result[validate_index] = ValidateResult::Ok;
    }
    validate_piece_touched[validate_index] = true;
    validate_slot_result[validate_slot][validate_index] =
        static_cast<uint8_t>(validate_piece_result[validate_index]);

    Serial.print("   ");
    Serial.print(VALIDATE_HINTS[type]);
    Serial.print(' ');
    Serial.print(static_cast<int>(piece) + 1);
    Serial.print("/5: ");
    Serial.print(validate_result_name(validate_piece_result[validate_index]));
    if (validate_sweep_samples > 0)
    {
        Serial.print(" raw=");
        Serial.print(validate_sweep_min);
        Serial.print("..");
        Serial.print(validate_sweep_max);
        Serial.print(" band=");
        Serial.print(piece_band_low(validate_slot, band));
        Serial.print("..");
        Serial.print(piece_band_high(validate_slot, band));
        Serial.print(" n=");
        Serial.print(validate_sweep_samples);
        if (validate_sweep_bad > 0)
        {
            Serial.print(" out=");
            Serial.print(validate_sweep_bad);
        }
        if (validate_sweep_sum > 0)
        {
            Serial.print(" mean=");
            Serial.print(validate_sweep_sum / validate_sweep_samples);
        }
    }
    if (validate_sweep_read_fail > 0)
    {
        Serial.print(" readfail=");
        Serial.print(validate_sweep_read_fail);
    }
    Serial.println();

    validate_update_next();
    validate_phase = ValidatePhase::Verdict;
    validate_led_set(validate_piece_result[validate_index] == ValidateResult::Ok ?
                         ValidateLed::Good :
                         ValidateLed::Bad);

    /* The verdict LED stays lit while the sector is erased, so the save does
     * not add a second pause on top of the measurement */
    if (validate_unsaved < 0xFF)
    {
        ++validate_unsaved;
    }
    if (validate_unsaved >= VALIDATE_SAVE_EVERY)
    {
        validate_store_save(true);
    }

    validate_verdict_start = millis();
    validate_verdict_blink = 0;
    validate_verdict_on    = true;
}

static void validate_enter_remove()
{
    validate_phase        = ValidatePhase::WaitRemove;
    validate_remove_start = millis();
    validate_remove_blink = 0;
    validate_remove_on    = true;
    validate_led_set(ValidateLed::Remove);
}

static void validate_poll_verdict()
{
    const uint32_t elapsed = millis() - validate_verdict_start;

    if (validate_piece_result[validate_index] == ValidateResult::Fail)
    {
        if ((elapsed - validate_verdict_blink) >= VALIDATE_BLINK_MS)
        {
            validate_verdict_blink = elapsed;
            validate_verdict_on    = !validate_verdict_on;
            led_strip_fill(validate_verdict_on ? LedColors::RED : LedColors::OFF);
            led_strip_show();
        }
    }
    if (elapsed < VALIDATE_VERDICT_MS)
    {
        return;
    }

    validate_enter_remove();
    Serial.println("   remove the piece (purple)");
}

/* Amber waits for a piece, purple waits for the piece to leave: the verdict
 * colour is held long enough to read, then the removal prompt takes over.
 * The slot is re-read once a second only, so the blink itself stays visible
 * between two half-second acquisitions */
static void validate_poll_remove()
{
    const uint32_t elapsed = millis() - validate_remove_start;

    if ((elapsed - validate_remove_blink) >= VALIDATE_REMOVE_BLINK_MS)
    {
        validate_remove_blink = elapsed;
        validate_remove_on    = !validate_remove_on;
        led_strip_fill(validate_remove_on ? LedColors::MAGENTA : LedColors::OFF);
        led_strip_show();
    }

    int16_t mean = 0;
    if (!validate_read_slot(validate_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }
    if (!validate_is_present(mean))
    {
        validate_track_empty(mean);
        validate_advance();
    }
}

static void validate_poll_empty()
{
    int16_t mean = 0;
    if (!validate_read_slot(validate_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }

    if (!validate_empty_open)
    {
        validate_plateau_add(mean);
        if (!validate_plateau_stable(VALIDATE_STABLE_COUNT, VALIDATE_STABLE_SPAN))
        {
            return;
        }
        validate_empty_open    = true;
        validate_empty_start   = millis();
        validate_empty_min     = static_cast<uint16_t>(mean);
        validate_empty_max     = static_cast<uint16_t>(mean);
        validate_empty_samples = 1;
        validate_empty_sum     = static_cast<uint32_t>(mean);
        validate_plateau_reset();
        Serial.println("   empty stable: measuring (2 s), keep it clear");
        return;
    }

    if (static_cast<uint16_t>(mean) < validate_empty_min)
    {
        validate_empty_min = static_cast<uint16_t>(mean);
    }
    if (static_cast<uint16_t>(mean) > validate_empty_max)
    {
        validate_empty_max = static_cast<uint16_t>(mean);
    }
    validate_empty_sum += static_cast<uint32_t>(mean);
    ++validate_empty_samples;
    if ((millis() - validate_empty_start) < VALIDATE_EMPTY_MS)
    {
        return;
    }

    validate_empty_mean = static_cast<uint16_t>(validate_empty_sum / validate_empty_samples);
    Serial.print("   empty ");
    Serial.print(validate_empty_min);
    Serial.print("..");
    Serial.print(validate_empty_max);
    Serial.print("  (");
    Serial.print(validate_empty_samples);
    Serial.println(" samples)");

    validate_enter_wait();
}

void validate_begin(uint8_t slot)
{
    validate_active  = true;
    validate_session = true;
    validate_slot    = slot;
    validate_index   = 0;
    validate_next    = 1;

    /* V is an entry point into the campaign, not a reset: the other slots
     * keep their results. A slot only keeps preserved piece verdicts when it
     * was left partially valid by a threshold change; a finished slot chosen
     * again is redone from scratch unless F forgot it first */
    const bool preserve = !validate_slot_done[slot] && validate_slot_has_preserved_results(slot);
    if (!preserve)
    {
        validate_slot_ok[slot]   = 0;
        validate_slot_fail[slot] = 0;
        validate_slot_skip[slot] = 0;
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
        }
    }
    validate_slot_done[slot] = false;
    validate_return_valid    = false;
    validate_return_slot     = 0;

    Serial.println("\n--- BEGIN VALIDATION SESSION ---");
    Serial.println("   sweep each piece over the whole slot");
    Serial.println("   s skip, S skip slot, n redo, b back");
    Serial.println("   i report, F forget, j jump, q pause");
    validate_start_slot();
    if (validate_session)
    {
        validate_store_save(true);
    }
}

bool validate_is_active()
{
    return validate_active;
}

bool validate_session_paused()
{
    validate_store_load();
    return validate_session && !validate_active;
}

/* Read-only view of the flash record: loads it if this power cycle has not
 * looked yet, then prints the summary without resuming anything */
void validate_print_stored_report()
{
    validate_store_load();
    validate_print_report();
}

/* Ask which slot to forget: digits pick one, 'a' wipes the whole campaign,
 * 0 or a timeout cancels. The prompt lives here because the same key runs
 * from the shell and from inside a session */
static bool validate_ask_forget_target(uint8_t &slot, bool &all)
{
    constexpr uint32_t ENTRY_TIMEOUT_MS = 10000;

    uint16_t value         = 0;
    bool any               = false;
    const uint32_t started = millis();

    Serial.print("   forget: slot 1-");
    Serial.print(static_cast<int>(GASPETTO_ADC_SLOTS));
    Serial.print(", a = all, 0 cancels ? ");

    while (millis() - started < ENTRY_TIMEOUT_MS)
    {
        if (Serial.available() <= 0)
        {
            delay(1);
            continue;
        }

        const int incoming = Serial.read();

        if (incoming == 'a' || incoming == 'A')
        {
            Serial.println("a");
            all = true;
            return true;
        }
        if (incoming >= '0' && incoming <= '9')
        {
            value = static_cast<uint16_t>(value * 10 + (incoming - '0'));
            any   = true;
            Serial.print(static_cast<char>(incoming));
            continue;
        }
        if (incoming == '\r' || incoming == '\n')
        {
            if (any)
            {
                Serial.println();
                break;
            }
            continue;
        }

        /* Any other byte ends the entry once a digit is in, the same rule the
         * slot prompt follows; without digits it cancels */
        if (any)
        {
            Serial.println();
            break;
        }
        Serial.println(" [cancelled]");
        return false;
    }

    if (!any)
    {
        Serial.println("   nothing given");
        return false;
    }
    if (value == 0)
    {
        Serial.println("   cancelled");
        return false;
    }
    if (value > GASPETTO_ADC_SLOTS)
    {
        Serial.println("   no such slot");
        return false;
    }

    slot = static_cast<uint8_t>(value - 1);
    all  = false;
    return true;
}

/* Continue the campaign at another slot as a detour: the target slot is
 * (re)validated, every other slot keeps its stored counters, and the walk
 * comes back to where it was once the detour's slot is done */
static void validate_jump_to(uint8_t slot)
{
    if (!validate_return_valid)
    {
        /* The place to come back to is the slot being walked if it was not
         * finished, otherwise the next one. A jump to that same next slot is
         * not a detour and must keep advancing normally */
        uint8_t returnSlot = validate_slot;
        if ((validate_phase == ValidatePhase::SlotDone) || validate_slot_done[validate_slot])
        {
            returnSlot = static_cast<uint8_t>(validate_slot + 1);
        }
        if ((returnSlot < GASPETTO_ADC_SLOTS) && (returnSlot != slot))
        {
            validate_return_slot  = returnSlot;
            validate_return_valid = true;
        }
    }

    const bool preserve = !validate_slot_done[slot] && validate_slot_has_preserved_results(slot);
    if (!preserve)
    {
        validate_slot_ok[slot]   = 0;
        validate_slot_fail[slot] = 0;
        validate_slot_skip[slot] = 0;
        for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
        {
            validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
        }
    }
    validate_slot_done[slot] = false;
    validate_slot            = slot;
    validate_start_slot();
    if (validate_session)
    {
        validate_store_save(true);
    }
    if (validate_return_valid)
    {
        Serial.print("   detour: back to slot ");
        Serial.print(static_cast<int>(validate_return_slot) + 1);
        Serial.println(" after this one");
    }
}

/* Jump key, usable from the shell and from inside a session. From the shell
 * it also brings a paused campaign back to life; asking the slot before
 * activating means a cancelled prompt changes nothing */
void validate_jump_prompt()
{
    validate_store_load();
    if (!validate_session)
    {
        Serial.println("   no stored validation: V starts a session");
        return;
    }

    const uint8_t slot = shell_ask_slot("jump");
    if (slot == 0)
    {
        return;
    }

    validate_active = true;
    validate_jump_to(static_cast<uint8_t>(slot - 1));
}

/* Forget one slot or the whole campaign. A forgotten slot loses its stored
 * counters; forgetting the slot in progress also drops its partial results
 * and restarts it from the empty measurement. Forgetting all ends the
 * session and clears the flash record */
void validate_forget_prompt()
{
    validate_store_load();
    if (!validate_session)
    {
        Serial.println("   no stored validation to forget");
        return;
    }

    uint8_t slot = 0;
    bool all     = false;
    if (!validate_ask_forget_target(slot, all))
    {
        return;
    }

    if (all)
    {
        if (!shell_ask_yes_no("forget all stored slots"))
        {
            Serial.println("   kept");
            return;
        }
        validate_active  = false;
        validate_session = false;
        validate_phase   = ValidatePhase::Done;
        validate_led_set(ValidateLed::Off);
        validate_clear_campaign();
        validate_store_save(false);
        Serial.println("   all validation results forgotten");
        return;
    }

    validate_slot_ok[slot]   = 0;
    validate_slot_fail[slot] = 0;
    validate_slot_skip[slot] = 0;
    validate_slot_done[slot] = false;
    for (uint8_t index = 0; index < VALIDATE_COUNT; ++index)
    {
        validate_slot_result[slot][index] = static_cast<uint8_t>(ValidateResult::None);
    }

    Serial.print("   slot ");
    Serial.print(static_cast<int>(slot) + 1);
    if (slot == validate_slot)
    {
        /* The slot being walked is forgotten too: its partial results must
         * go, and the walk restarts from the empty measurement so the
         * summary and the strip stay coherent */
        validate_index = 0;
        validate_next  = 1;
        validate_reset_scratch();
        validate_reset_empty();
        validate_phase = ValidatePhase::Empty;
        if (validate_active)
        {
            validate_led_set(ValidateLed::Waiting);
            Serial.println(" forgotten: leave it empty, the walk restarts there");
        }
        else
        {
            Serial.println(" forgotten: it restarts from the empty measurement");
        }
    }
    else
    {
        Serial.println(" forgotten");
    }

    validate_store_save(true);
}

void validate_print_resume_point()
{
    if (validate_phase == ValidatePhase::SlotDone)
    {
        Serial.print("end of slot ");
        Serial.print(static_cast<int>(validate_slot) + 1);
        return;
    }
    if (validate_phase == ValidatePhase::Empty)
    {
        Serial.print("slot ");
        Serial.print(static_cast<int>(validate_slot) + 1);
        Serial.print(", empty measurement");
        return;
    }

    const uint8_t type = static_cast<uint8_t>(validate_index / VALIDATE_PIECES);
    Serial.print("slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.print(", ");
    Serial.print(VALIDATE_HINTS[type]);
    Serial.print(' ');
    Serial.print(static_cast<int>(validate_index % VALIDATE_PIECES) + 1);
    Serial.print("/5");
}

void validate_resume()
{
    if (!validate_session)
    {
        return;
    }
    validate_active = true;

    Serial.print("\n--- VALIDATE resumed, slot ");
    Serial.print(static_cast<int>(validate_slot) + 1);
    Serial.println(" ---");
    validate_print_report();

    switch (validate_phase)
    {
    case ValidatePhase::Empty:
        validate_empty_open    = false;
        validate_empty_samples = 0;
        validate_plateau_reset();
        validate_led_set(ValidateLed::Waiting);
        Serial.println("   leave the slot empty, holding still (2 s)");
        return;
    case ValidatePhase::WaitPiece:
        validate_enter_wait();
        return;
    case ValidatePhase::Settle:
    case ValidatePhase::Sweep:
        /* The sweep was cut short: the piece must be measured again over the
         * whole move, so restart it from the stable pose */
        validate_piece_result[validate_index] = ValidateResult::None;
        validate_slot_result[validate_slot][validate_index] =
            static_cast<uint8_t>(ValidateResult::None);
        validate_piece_touched[validate_index] = false;
        validate_update_next();
        validate_enter_wait();
        return;
    case ValidatePhase::Verdict:
    case ValidatePhase::WaitRemove:
        validate_enter_remove();
        Serial.println("   remove the piece (purple)");
        return;
    case ValidatePhase::SlotDone:
        validate_next_slot();
        return;
    case ValidatePhase::Done:
    default:
        validate_active = false;
        return;
    }
}

void validate_key(char key)
{
    if (!validate_active)
    {
        return;
    }

    if (key == 'q')
    {
        validate_active = false;
        validate_led_set(ValidateLed::Off);
        validate_plateau_reset();
        validate_store_save(true);
        Serial.print("   paused at ");
        validate_print_resume_point();
        Serial.println();
        validate_print_report();
        return;
    }

    if (key == 'r' || key == 'i')
    {
        validate_print_report();
        return;
    }

    if (key == 'j')
    {
        validate_jump_prompt();
        return;
    }

    if (key == 'F')
    {
        validate_forget_prompt();
        return;
    }

    if (key == 's')
    {
        if (validate_phase == ValidatePhase::Empty)
        {
            Serial.println("   the empty measurement cannot be skipped");
            return;
        }
        if (validate_phase == ValidatePhase::SlotDone)
        {
            Serial.println("   the slot is already finished");
            return;
        }
        validate_piece_result[validate_index] = ValidateResult::Skip;
        validate_slot_result[validate_slot][validate_index] =
            static_cast<uint8_t>(ValidateResult::Skip);
        validate_piece_touched[validate_index] = true;
        validate_update_next();
        validate_enter_remove();
        Serial.print("   skipped ");
        validate_print_resume_point();
        Serial.println("; remove the piece (purple)");
        return;
    }

    if (key == 'S')
    {
        if ((validate_phase == ValidatePhase::Empty) || (validate_phase == ValidatePhase::SlotDone))
        {
            Serial.println("   the slot is already finished");
            return;
        }
        for (uint8_t index = validate_index; index < VALIDATE_COUNT; ++index)
        {
            if (validate_piece_result[index] == ValidateResult::None)
            {
                validate_piece_result[index] = ValidateResult::Skip;
                validate_slot_result[validate_slot][index] =
                    static_cast<uint8_t>(ValidateResult::Skip);
                validate_piece_touched[index] = true;
            }
        }
        validate_next = VALIDATE_COUNT;
        validate_enter_remove();
        Serial.println("   rest of the slot skipped; remove the piece (purple)");
        validate_store_save(true);
        return;
    }

    if (key == 'n')
    {
        if ((validate_phase == ValidatePhase::Empty) || (validate_phase == ValidatePhase::SlotDone))
        {
            Serial.println("   no piece to redo");
            return;
        }
        validate_piece_result[validate_index] = ValidateResult::None;
        validate_slot_result[validate_slot][validate_index] =
            static_cast<uint8_t>(ValidateResult::None);
        validate_piece_touched[validate_index] = false;
        validate_update_next();
        Serial.println("   redo the current piece");
        validate_enter_wait();
        return;
    }

    if (key == 'b')
    {
        if ((validate_phase == ValidatePhase::Empty) || (validate_phase == ValidatePhase::SlotDone))
        {
            Serial.println("   no previous piece in this slot");
            return;
        }
        uint8_t previous = VALIDATE_COUNT;
        for (uint8_t index = validate_index; index > 0; --index)
        {
            const uint8_t candidate = static_cast<uint8_t>(index - 1);
            if (validate_piece_touched[candidate])
            {
                previous = candidate;
                break;
            }
        }
        if (previous >= VALIDATE_COUNT)
        {
            Serial.println("   first piece of the slot");
            return;
        }
        validate_clear_piece(previous);
        validate_back_index = static_cast<int8_t>(previous);
        validate_enter_remove();
        Serial.print("   back to ");
        Serial.print(VALIDATE_HINTS[previous / VALIDATE_PIECES]);
        Serial.print(' ');
        Serial.print(static_cast<int>(previous % VALIDATE_PIECES) + 1);
        Serial.println("/5: remove the current piece (purple) first");
        return;
    }

    Serial.println("   validate: n redo, b previous, s skip, S skip slot");
    Serial.println("   i report, F forget, j jump, q pause");
}

void validate_poll()
{
    int16_t mean = 0;
    if (!validate_active)
    {
        return;
    }

    switch (validate_phase)
    {
    case ValidatePhase::Empty:
        validate_poll_empty();
        return;
    case ValidatePhase::Verdict:
        validate_poll_verdict();
        return;
    case ValidatePhase::WaitRemove:
        validate_poll_remove();
        return;
    case ValidatePhase::SlotDone:
        if ((millis() - validate_slot_hold_start) >= VALIDATE_SLOT_HOLD_MS)
        {
            validate_next_slot();
        }
        return;
    case ValidatePhase::Done:
        return;
    default:
        break;
    }

    if (!validate_read_slot(validate_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        if (validate_phase == ValidatePhase::Sweep)
        {
            ++validate_sweep_read_fail;
        }
        return;
    }

    switch (validate_phase)
    {
    case ValidatePhase::WaitPiece:
        if (validate_is_present(mean))
        {
            validate_phase = ValidatePhase::Settle;
            validate_plateau_reset();
            Serial.println("   piece detected: hold still, the sweep starts when it settles");
        }
        else if (!validate_wait_hinted &&
                 ((millis() - validate_wait_start) >= VALIDATE_WAIT_HINT_MS))
        {
            validate_wait_hinted = true;
            Serial.println("   no piece detected: check the placement, or s skips it");
        }
        return;
    case ValidatePhase::Settle:
        if (!validate_is_present(mean))
        {
            validate_phase       = ValidatePhase::WaitPiece;
            validate_wait_start  = millis();
            validate_wait_hinted = false;
            validate_plateau_reset();
            return;
        }
        validate_plateau_add(mean);
        if (!validate_plateau_stable(VALIDATE_SETTLE_COUNT, VALIDATE_SETTLE_SPAN))
        {
            return;
        }
        validate_plateau_reset();
        validate_open_sweep();
        return;
    case ValidatePhase::Sweep:
        validate_sweep_sample(mean);
        if ((millis() - validate_sweep_start) >= VALIDATE_SWEEP_MS)
        {
            validate_finalize_piece();
        }
        return;
    default:
        return;
    }
}
