/* Empirical per-slot tune: walk the real pieces at the centre and the four
 * corners, then generate the row from the measured ranges. Everything stays
 * in RAM; the block printed at stop is what gets pasted into
 * piece_thresholds.h */
#include "hwtest.h"
#include "led_strip.h"

/* A type index, in the order TUNE_TYPE_HINTS and BAND_TO_PIECE use */
constexpr uint8_t TUNE_TYPE_COUNT = 4;

/* Colour of each type. The operator handles the pieces by colour, so the
 * walk speaks in colours and never asks anyone to read a piece name; the
 * bench firmware owns the mapping from a colour to the band the shared table
 * describes. The bands ascend with the raw reading, and this batch reads the
 * greens lowest and the blues highest, which is why the band order below is
 * not the historical one: BAND_TO_PIECE in piece_decode.h carries the same */
static const char *const TUNE_TYPE_HINTS[TUNE_TYPE_COUNT] = {
    "green 4mm",  /* FORWARD: band 0, the most negative */
    "blue 4mm",   /* TURN_LEFT: band 4, the most positive */
    "yellow 1mm", /* TURN_RIGHT: band 1, the weak negative */
    "red 1mm",    /* LOOP_CALL: band 3, the weak positive */
};

/* Detector thresholds, in counts. The weakest piece reads about 600 counts
 * away from idle, so 200 separates it from an empty slot with margin while
 * still catching a piece landing slightly off centre */
constexpr uint16_t TUNE_PRESENT_DELTA = 200;

/* A plateau is six readings whose span stays inside 40 counts: one reading
 * is a fifteen sample mean already, and 40 counts is under 2 % of the
 * weakest piece, so the window can lock on a reading that drifts by a few
 * counts while the piece settles */
constexpr uint8_t TUNE_STABLE_COUNT = 6;
constexpr uint16_t TUNE_STABLE_SPAN = 40;

constexpr uint16_t TUNE_ROUND_STEP = 5;

static int16_t window[TUNE_STABLE_COUNT] = {};
static uint8_t window_count              = 0;
static uint8_t window_next               = 0;

static int32_t tune_gap(int32_t left, int32_t right)
{
    return left > right ? left - right : right - left;
}

static bool tune_read_slot(uint8_t slot, int16_t &mean)
{
    const AdsTestEntry &entry = ADS_TESTS[slot / 4];
    const uint8_t channel     = static_cast<uint8_t>(slot % 4);

    if (ads_read_single_ended_mean(&entry, channel, mean))
    {
        return true;
    }
    ads_recover_module(&entry);
    return ads_read_single_ended_mean(&entry, channel, mean);
}

static void tune_plateau_reset()
{
    window_count = 0;
    window_next  = 0;
}

static void tune_plateau_add(int16_t mean)
{
    window[window_next] = mean;
    window_next         = static_cast<uint8_t>((window_next + 1) % TUNE_STABLE_COUNT);
    if (window_count < TUNE_STABLE_COUNT)
    {
        ++window_count;
    }
}

static bool tune_plateau_stable()
{
    if (window_count < TUNE_STABLE_COUNT)
    {
        return false;
    }

    int16_t lowest  = window[0];
    int16_t highest = window[0];
    for (uint8_t index = 1; index < TUNE_STABLE_COUNT; ++index)
    {
        lowest  = window[index] < lowest ? window[index] : lowest;
        highest = window[index] > highest ? window[index] : highest;
    }
    return static_cast<uint16_t>(highest - lowest) <= TUNE_STABLE_SPAN;
}

static int16_t tune_plateau_mean()
{
    int32_t sum = 0;
    for (uint8_t index = 0; index < window_count; ++index)
    {
        sum += window[index];
    }
    return static_cast<int16_t>(sum / static_cast<int32_t>(window_count));
}

static uint16_t tune_round5(int32_t value)
{
    if (value <= 0)
    {
        return 0;
    }
    if (value >= 65530)
    {
        return 65530;
    }
    return static_cast<uint16_t>(((value + (TUNE_ROUND_STEP / 2)) / TUNE_ROUND_STEP) *
                                 TUNE_ROUND_STEP);
}

/* ========================================== */
/* Tune mode */
/* ========================================== */
/* Per-slot state machine: measure the empty level, then the centre and the
 * four corners of each piece, and build the row from the measured ranges.
 * Everything stays in RAM: the block printed at stop is what gets pasted
 * into piece_thresholds.h */
enum class TunePhase : uint8_t
{
    Empty,
    Piece,
    Done
};

/* The strip says where the measurement stands without the operator reading
 * the console: amber waits for a stable piece, green means the sample is
 * being taken, a green blink asks for the next corner, red means the piece
 * left the slot or must be removed before the next one */
enum class TuneLed : uint8_t
{
    Off,
    Waiting,
    Measuring,
    Move,
    Left
};

constexpr uint16_t TUNE_EMPTY_MS = 2000;
constexpr int32_t TUNE_MIN_GAP   = 100;
constexpr uint8_t TUNE_PIECES    = 5;
constexpr uint8_t TUNE_COUNT     = 20;
constexpr uint8_t TUNE_POSITIONS = 5; /* centre, then the four corners */

/* Types with a physical piece, in the band order the row uses; the empty is
 * measured separately between TURN_RIGHT and LOOP_CALL */
static const uint8_t TUNE_TYPES[4] = {0, 2, 3, 1};

/* Band name for a type index, so an overlap can name the two sides of the
 * boundary it breaks */
static const char *const TUNE_BAND_NAMES[4] = {
    "FORWARD",    /* type 0, green 4mm */
    "TURN_LEFT",  /* type 1, blue 4mm */
    "TURN_RIGHT", /* type 2, yellow 1mm */
    "LOOP_CALL",  /* type 3, red 1mm */
};

static bool tune_active                                          = false;
static bool tune_prompted                                        = false;
static bool tune_window_open                                     = false;
static bool tune_leave_hinted                                    = false;
static bool tune_present_hinted                                  = false;
static bool tune_wait_clear                                      = false;
static bool tune_partial                                         = false;
static bool tune_led_powered                                     = false;
static uint8_t tune_redo_start                                   = 0;
static uint8_t tune_redo_end                                     = 0;
static TuneLed tune_led                                          = TuneLed::Off;
static TunePhase tune_phase                                      = TunePhase::Empty;
static uint8_t tune_slot                                         = 0;
static uint8_t tune_index                                        = 0;
static uint8_t tune_position                                     = 0;
static bool tune_valid[TUNE_COUNT]                               = {};
static int16_t tune_piece_min[TUNE_COUNT]                        = {};
static int16_t tune_piece_max[TUNE_COUNT]                        = {};
static int16_t tune_piece_mean[TUNE_COUNT]                       = {};
static int16_t tune_piece_values[TUNE_COUNT][TUNE_POSITIONS]     = {};
static uint16_t tune_empty_min                                   = 0;
static uint16_t tune_empty_max                                   = 0;
static uint16_t tune_empty_mean                                  = 0;
static uint16_t tune_empty_samples                               = 0;
static uint16_t tune_rows[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {};
static bool tune_slot_done[GASPETTO_ADC_SLOTS]                   = {};
static bool tune_slot_fail[GASPETTO_ADC_SLOTS]                   = {};
static uint32_t tune_start                                       = 0;
static int16_t tune_min                                          = 0;
static int16_t tune_max                                          = 0;
static int32_t tune_sum                                          = 0;
static uint16_t tune_samples                                     = 0;

/* ========================================== */
/* Flash record */
/* ========================================== */
/* The walk in progress is kept in sector 6, away from the validation record
 * in sector 7: erasing this sector never touches it, even if the power drops
 * mid-write. The upload guard in platformio.ini keeps the application below
 * 0x08040000 so the sector can never hold code */
constexpr uint32_t TUNE_STORE_ADDRESS      = 0x08040000UL;
constexpr uint32_t TUNE_STORE_SECTOR       = FLASH_SECTOR_6;
constexpr uint8_t TUNE_STORE_MAGIC_A       = 0x54; /* 'T' */
constexpr uint8_t TUNE_STORE_MAGIC_B       = 0x55; /* 'U' */
constexpr uint8_t TUNE_STORE_VERSION       = 1;
constexpr uint16_t TUNE_STORE_HEADER       = 20;
constexpr uint16_t TUNE_STORE_PIECE_SIZE   = 17;
constexpr uint16_t TUNE_STORE_CHECKSUM_POS = TUNE_STORE_HEADER + TUNE_COUNT * TUNE_STORE_PIECE_SIZE;
constexpr uint16_t TUNE_STORE_SIZE         = TUNE_STORE_CHECKSUM_POS + 2;
constexpr uint16_t TUNE_STORE_WORDS        = (TUNE_STORE_SIZE + 3) / 4;

static_assert(TUNE_STORE_SIZE <= STORE_BUFFER_SIZE,
              "the tune record must fit the shared store buffer");

static bool tune_store_loaded    = false;
static bool tune_store_resumable = false;

/* The sector holding the record is erased before every write: one second of
 * stall, which is why the walk saves at piece boundaries and not on every
 * reading */
static void tune_store_erase()
{
    if (store_flash_erase(TUNE_STORE_SECTOR))
    {
        Serial.println("   [flash cleared]");
    }
    else
    {
        Serial.println("   [flash] tune erase failed");
    }
}

static void tune_store_save()
{
    if (tune_phase == TunePhase::Done)
    {
        tune_store_erase();
        tune_store_resumable = false;
        return;
    }

    store_reset();
    store_put_u8(0, TUNE_STORE_MAGIC_A);
    store_put_u8(1, TUNE_STORE_MAGIC_B);
    store_put_u8(2, TUNE_STORE_VERSION);
    store_put_u8(3, 1);
    store_put_u8(4, tune_slot);
    store_put_u8(5, tune_index);
    store_put_u8(6, tune_position);
    store_put_u8(7, static_cast<uint8_t>(tune_phase));
    store_put_u8(8, tune_partial ? 1 : 0);
    store_put_u8(9, tune_redo_start);
    store_put_u8(10, tune_redo_end);
    store_put_u16(12, tune_empty_min);
    store_put_u16(14, tune_empty_max);
    store_put_u16(16, tune_empty_mean);
    store_put_u16(18, tune_empty_samples);

    for (uint8_t index = 0; index < TUNE_COUNT; ++index)
    {
        const uint16_t base =
            static_cast<uint16_t>(TUNE_STORE_HEADER + index * TUNE_STORE_PIECE_SIZE);
        store_put_u8(base, tune_valid[index] ? 1 : 0);
        store_put_u16(base + 1, static_cast<uint16_t>(tune_piece_min[index]));
        store_put_u16(base + 3, static_cast<uint16_t>(tune_piece_max[index]));
        store_put_u16(base + 5, static_cast<uint16_t>(tune_piece_mean[index]));
        for (uint8_t position = 0; position < TUNE_POSITIONS; ++position)
        {
            store_put_u16(static_cast<uint16_t>(base + 7 + position * 2),
                          static_cast<uint16_t>(tune_piece_values[index][position]));
        }
    }

    store_put_u16(TUNE_STORE_CHECKSUM_POS, store_checksum(TUNE_STORE_CHECKSUM_POS));

    const bool written = store_flash_save(TUNE_STORE_ADDRESS, TUNE_STORE_SECTOR, TUNE_STORE_SIZE);

    tune_store_resumable = written;
    Serial.println(written ? "   [flash saved]" : "   [flash] tune save failed");
}

static void tune_store_load()
{
    if (tune_store_loaded)
    {
        return;
    }
    tune_store_loaded = true;

    store_flash_load(TUNE_STORE_ADDRESS, TUNE_STORE_SIZE);

    if ((store_get_u8(0) != TUNE_STORE_MAGIC_A) || (store_get_u8(1) != TUNE_STORE_MAGIC_B) ||
        (store_get_u8(2) != TUNE_STORE_VERSION) || (store_get_u8(3) == 0))
    {
        return;
    }
    if (store_checksum(TUNE_STORE_CHECKSUM_POS) != store_get_u16(TUNE_STORE_CHECKSUM_POS))
    {
        Serial.println("   tune flash checksum bad, ignored");
        return;
    }

    const uint8_t slot      = store_get_u8(4);
    const uint8_t index     = store_get_u8(5);
    const uint8_t position  = store_get_u8(6);
    const uint8_t phase     = store_get_u8(7);
    const bool partial      = store_get_u8(8) != 0;
    const uint8_t redoStart = store_get_u8(9);
    const uint8_t redoEnd   = store_get_u8(10);
    if ((slot >= GASPETTO_ADC_SLOTS) || (index >= TUNE_COUNT) || (position >= TUNE_POSITIONS) ||
        ((phase != static_cast<uint8_t>(TunePhase::Empty)) &&
         (phase != static_cast<uint8_t>(TunePhase::Piece))) ||
        (partial && ((redoStart >= redoEnd) || (redoEnd > TUNE_COUNT))))
    {
        Serial.println("   tune flash record invalid, ignored");
        return;
    }

    tune_slot          = slot;
    tune_index         = index;
    tune_position      = position;
    tune_phase         = static_cast<TunePhase>(phase);
    tune_partial       = partial;
    tune_redo_start    = redoStart;
    tune_redo_end      = redoEnd;
    tune_empty_min     = store_get_u16(12);
    tune_empty_max     = store_get_u16(14);
    tune_empty_mean    = store_get_u16(16);
    tune_empty_samples = store_get_u16(18);

    for (uint8_t pieceIndex = 0; pieceIndex < TUNE_COUNT; ++pieceIndex)
    {
        const uint16_t base =
            static_cast<uint16_t>(TUNE_STORE_HEADER + pieceIndex * TUNE_STORE_PIECE_SIZE);
        tune_valid[pieceIndex]      = store_get_u8(base) != 0;
        tune_piece_min[pieceIndex]  = static_cast<int16_t>(store_get_u16(base + 1));
        tune_piece_max[pieceIndex]  = static_cast<int16_t>(store_get_u16(base + 3));
        tune_piece_mean[pieceIndex] = static_cast<int16_t>(store_get_u16(base + 5));
        for (uint8_t piecePosition = 0; piecePosition < TUNE_POSITIONS; ++piecePosition)
        {
            tune_piece_values[pieceIndex][piecePosition] = static_cast<int16_t>(
                store_get_u16(static_cast<uint16_t>(base + 7 + piecePosition * 2)));
        }
    }

    tune_store_resumable = true;
}

static uint8_t tune_type(uint8_t index)
{
    return TUNE_TYPES[index / TUNE_PIECES];
}

static uint8_t tune_piece(uint8_t index)
{
    return static_cast<uint8_t>(index % TUNE_PIECES);
}

/* Aggregate of the pieces measured so far for one type, with the piece that
 * holds each extreme, so a live overlap can name both sides of the boundary */
static uint8_t tune_type_range(uint8_t type, int32_t &low, int32_t &high, uint8_t &lowIndex,
                               uint8_t &highIndex)
{
    uint8_t count = 0;

    low       = 32767;
    high      = -32768;
    lowIndex  = 0xFF;
    highIndex = 0xFF;
    for (uint8_t index = 0; index < TUNE_COUNT; ++index)
    {
        if (!tune_valid[index] || (tune_type(index) != type))
        {
            continue;
        }
        ++count;
        if (tune_piece_min[index] < low)
        {
            low      = tune_piece_min[index];
            lowIndex = index;
        }
        if (tune_piece_max[index] > high)
        {
            high      = tune_piece_max[index];
            highIndex = index;
        }
    }
    return count;
}

static void tune_report_overlap(const char *leftBand, const char *leftHint, int32_t leftValue,
                                uint8_t leftIndex, const char *rightBand, const char *rightHint,
                                int32_t rightValue, uint8_t rightIndex)
{
    Serial.print("   OVERLAP: ");
    Serial.print(leftBand);
    if (leftHint[0] != '\0')
    {
        Serial.print(' ');
        Serial.print(leftHint);
    }
    Serial.print(" max ");
    Serial.print(leftValue);
    if (leftIndex < TUNE_COUNT)
    {
        Serial.print(" (piece ");
        Serial.print(static_cast<int>(tune_piece(leftIndex)) + 1);
        Serial.print("/5, ");
        Serial.print(tune_piece_min[leftIndex]);
        Serial.print("..");
        Serial.print(tune_piece_max[leftIndex]);
        Serial.print(")");
    }
    Serial.print(" >= ");
    Serial.print(rightBand);
    if (rightHint[0] != '\0')
    {
        Serial.print(' ');
        Serial.print(rightHint);
    }
    Serial.print(" min ");
    Serial.print(rightValue);
    if (rightIndex < TUNE_COUNT)
    {
        Serial.print(" (piece ");
        Serial.print(static_cast<int>(tune_piece(rightIndex)) + 1);
        Serial.print("/5, ");
        Serial.print(tune_piece_min[rightIndex]);
        Serial.print("..");
        Serial.print(tune_piece_max[rightIndex]);
        Serial.print(")");
    }
    Serial.println();
}

/* What to change when no threshold can separate the two bands: the row shows
 * the conflict, the fix is mechanical. The upper empty has no piece and its
 * level does not move, so only the lower piece or the sensor distance helps */
static void tune_overlap_hint(uint8_t lowerType, uint8_t upperType)
{
    Serial.print("   fix: ");
    if (lowerType == 0xFF)
    {
        Serial.print("raise the ");
        Serial.print(TUNE_TYPE_HINTS[upperType]);
        Serial.print(" minimum with a guide or a stronger magnet");
    }
    else if (upperType == 0xFF)
    {
        Serial.print("lower the ");
        Serial.print(TUNE_TYPE_HINTS[lowerType]);
        Serial.print(" maximum with a weaker magnet or a sensor farther from the slot");
    }
    else
    {
        Serial.print("raise the ");
        Serial.print(TUNE_TYPE_HINTS[upperType]);
        Serial.print(" minimum (guide or stronger magnet) or lower the ");
        Serial.print(TUNE_TYPE_HINTS[lowerType]);
        Serial.print(" maximum (weaker magnet)");
    }
    Serial.println("; keep the sensor centred");
}

/* The operator watches the bench, not the terminal: two red bursts say an
 * overlap was just found. The measurement of the current piece is already
 * stored, so the pause costs nothing and the state machine restores the
 * normal colour after it */
static void tune_overlap_animation()
{
    if (!tune_led_powered)
    {
        digitalWrite(PIN_MOSFET_5V_LEDS, LOW);
        delay(RAIL_SETTLE_DELAY_MS);
        tune_led_powered = true;
    }

    for (uint8_t burst = 0; burst < 2; ++burst)
    {
        for (uint8_t flash = 0; flash < 3; ++flash)
        {
            led_strip_fill(LedColors::RED_BRIGHT);
            led_strip_show();
            delay(150);
            led_strip_fill(LedColors::OFF);
            led_strip_show();
            delay(150);
        }
        delay(300);
    }
}

/* Called after one piece is stored: as soon as the current type's extreme
 * crosses an already measured neighbour, say which bands and which pieces
 * conflict instead of waiting for the twentieth piece. Returns true when it
 * reported an overlap, so the caller can flash the strip once */
static bool tune_check_overlap(uint8_t index)
{
    const uint8_t type         = tune_type(index);
    bool reported              = false;
    int32_t low                = 0;
    int32_t high               = 0;
    int32_t neighbourLow       = 0;
    int32_t neighbourHigh      = 0;
    uint8_t lowIndex           = 0xFF;
    uint8_t highIndex          = 0xFF;
    uint8_t neighbourLowIndex  = 0xFF;
    uint8_t neighbourHighIndex = 0xFF;
    uint8_t count              = 0;
    uint8_t neighbourCount     = 0;

    count = tune_type_range(type, low, high, lowIndex, highIndex);
    if (count == 0)
    {
        return false;
    }

    if (type == 0)
    {
        /* Green's max is the lower side of the green/yellow boundary; yellow
         * may already be measured when green is redone after a full pass */
        neighbourCount =
            tune_type_range(2, neighbourLow, neighbourHigh, neighbourLowIndex, neighbourHighIndex);
        if ((neighbourCount != 0) && (high >= neighbourLow) && (highIndex == index))
        {
            tune_report_overlap(TUNE_BAND_NAMES[0], TUNE_TYPE_HINTS[0], high, highIndex,
                                TUNE_BAND_NAMES[2], TUNE_TYPE_HINTS[2], neighbourLow,
                                neighbourLowIndex);
            tune_overlap_hint(0, 2);
            reported = true;
        }
        return reported;
    }

    if (type == 2)
    {
        /* Yellow sits between green and the empty level */
        neighbourCount =
            tune_type_range(0, neighbourLow, neighbourHigh, neighbourLowIndex, neighbourHighIndex);
        if ((neighbourCount != 0) && (low <= neighbourHigh) && (lowIndex == index))
        {
            tune_report_overlap(TUNE_BAND_NAMES[0], TUNE_TYPE_HINTS[0], neighbourHigh,
                                neighbourHighIndex, TUNE_BAND_NAMES[2], TUNE_TYPE_HINTS[2], low,
                                lowIndex);
            tune_overlap_hint(0, 2);
            reported = true;
        }
        if ((tune_empty_min != 0) && (high >= static_cast<int32_t>(tune_empty_min)) &&
            (highIndex == index))
        {
            tune_report_overlap(TUNE_BAND_NAMES[2], TUNE_TYPE_HINTS[2], high, highIndex, "EMPTY",
                                "", tune_empty_min, 0xFF);
            tune_overlap_hint(2, 0xFF);
            reported = true;
        }
        return reported;
    }

    if (type == 3)
    {
        /* Red sits above the empty level */
        if ((tune_empty_max != 0) && (low <= static_cast<int32_t>(tune_empty_max)) &&
            (lowIndex == index))
        {
            tune_report_overlap("EMPTY", "", tune_empty_max, 0xFF, TUNE_BAND_NAMES[3],
                                TUNE_TYPE_HINTS[3], low, lowIndex);
            tune_overlap_hint(0xFF, 3);
            reported = true;
        }
        /* Red's max is the lower side of the red/blue boundary; blue may
         * already be measured when red is redone after a full pass */
        neighbourCount =
            tune_type_range(1, neighbourLow, neighbourHigh, neighbourLowIndex, neighbourHighIndex);
        if ((neighbourCount != 0) && (high >= neighbourLow) && (highIndex == index))
        {
            tune_report_overlap(TUNE_BAND_NAMES[3], TUNE_TYPE_HINTS[3], high, highIndex,
                                TUNE_BAND_NAMES[1], TUNE_TYPE_HINTS[1], neighbourLow,
                                neighbourLowIndex);
            tune_overlap_hint(3, 1);
            reported = true;
        }
        return reported;
    }

    if (type == 1)
    {
        /* Blue sits above red */
        neighbourCount =
            tune_type_range(3, neighbourLow, neighbourHigh, neighbourLowIndex, neighbourHighIndex);
        if ((neighbourCount != 0) && (low <= neighbourHigh) && (lowIndex == index))
        {
            tune_report_overlap(TUNE_BAND_NAMES[3], TUNE_TYPE_HINTS[3], neighbourHigh,
                                neighbourHighIndex, TUNE_BAND_NAMES[1], TUNE_TYPE_HINTS[1], low,
                                lowIndex);
            tune_overlap_hint(3, 1);
            reported = true;
        }
    }
    return reported;
}

static const char *tune_led_name(TuneLed state)
{
    switch (state)
    {
    case TuneLed::Waiting:
        return "amber";
    case TuneLed::Measuring:
        return "green";
    case TuneLed::Move:
        return "blink";
    case TuneLed::Left:
        return "red";
    case TuneLed::Off:
    default:
        return "off";
    }
}

static void tune_led_set(TuneLed state)
{
    if (state == tune_led)
    {
        return;
    }
    tune_led = state;
    Serial.print("   led ");
    Serial.println(tune_led_name(state));

    /* The shell rests with the 5V LED rail off, and an APA106 ignores every
     * frame while unpowered: raise it once for the session, after the settle
     * time the strip needs, and drop it again when the session goes dark */
    if (state == TuneLed::Off)
    {
        led_strip_fill(LedColors::OFF);
        led_strip_show();
        digitalWrite(PIN_MOSFET_5V_LEDS, HIGH);
        tune_led_powered = false;
        return;
    }
    if (!tune_led_powered)
    {
        digitalWrite(PIN_MOSFET_5V_LEDS, LOW);
        delay(RAIL_SETTLE_DELAY_MS);
        tune_led_powered = true;
    }

    switch (state)
    {
    case TuneLed::Waiting:
        led_strip_fill(LedColors::AMBER);
        break;
    case TuneLed::Measuring:
        led_strip_fill(LedColors::GREEN_BRIGHT);
        break;
    case TuneLed::Move:
        led_strip_fill(LedColors::GREEN_MAX);
        break;
    case TuneLed::Left:
        led_strip_fill(LedColors::RED);
        break;
    case TuneLed::Off:
    default:
        led_strip_fill(LedColors::OFF);
        break;
    }
    led_strip_show();
}

static void tune_window_reset()
{
    tune_start          = 0;
    tune_min            = 0;
    tune_max            = 0;
    tune_sum            = 0;
    tune_samples        = 0;
    tune_window_open    = false;
    tune_leave_hinted   = false;
    tune_present_hinted = false;
}

/* Four short green flashes mean the position is captured and the piece can
 * move to the next corner. The state changes to Move so the next prompt
 * sets the amber waiting colour instead of leaving the strip dark */
static void tune_move_animation()
{
    if (!tune_led_powered)
    {
        digitalWrite(PIN_MOSFET_5V_LEDS, LOW);
        delay(RAIL_SETTLE_DELAY_MS);
        tune_led_powered = true;
    }

    tune_led = TuneLed::Move;
    Serial.println("   led blink: move to the next corner");
    for (uint8_t flash = 0; flash < 4; ++flash)
    {
        led_strip_fill(LedColors::GREEN_MAX);
        led_strip_show();
        delay(100);
        led_strip_fill(LedColors::OFF);
        led_strip_show();
        delay(100);
    }
}

static void tune_print_position_prompt()
{
    const uint8_t type = tune_type(tune_index);

    Serial.print("   slot ");
    Serial.print(static_cast<int>(tune_slot) + 1);
    Serial.print(": ");
    if (tune_position == 0)
    {
        Serial.print("place ");
        Serial.print(TUNE_TYPE_HINTS[type]);
        Serial.print(" piece ");
        Serial.print(static_cast<int>(tune_piece(tune_index)) + 1);
        Serial.print("/5 at the centre, hold still");
    }
    else
    {
        Serial.print("move ");
        Serial.print(TUNE_TYPE_HINTS[type]);
        Serial.print(" piece ");
        Serial.print(static_cast<int>(tune_piece(tune_index)) + 1);
        Serial.print("/5 to corner ");
        Serial.print(static_cast<int>(tune_position));
        Serial.print("/4, hold still");
    }
    Serial.println();
}

static void tune_print_array()
{
    Serial.println("\n/* --- BEGIN TUNED PER-SLOT ROWS --- */");
    Serial.println("static const uint16_t "
                   "GASPETTO_ADC_SLOT_THRESHOLDS[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {");
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        const uint16_t *row = tune_slot_done[slot] ? tune_rows[slot] :
                                                     GASPETTO_ADC_SLOT_THRESHOLDS[slot];
        Serial.print("    /* slot ");
        Serial.print(static_cast<int>(slot) + 1);
        Serial.print(" */ { ");
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            Serial.print(row[column]);
            Serial.print(column + 1 < GASPETTO_ADC_COLS ? ", " : " }");
        }
        Serial.print(",");
        if (tune_slot_done[slot])
        {
            Serial.print(" /* ");
            Serial.print(tune_slot_fail[slot] ? "tuned, overlap" : "tuned");
            Serial.print(" */");
        }
        else
        {
            Serial.print(" /* compiled */");
        }
        Serial.println();
    }
    Serial.println("};");
    Serial.println("/* --- END TUNED PER-SLOT ROWS --- */");
}

static void tune_print_padded(const char *text, uint8_t width)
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

static void tune_print_range(const char *band, const char *hint, int32_t low, int32_t high,
                             int32_t gap, bool hasGap)
{
    Serial.print("   ");
    tune_print_padded(band, 10);
    Serial.print(' ');
    tune_print_padded(hint, 10);
    Serial.print(' ');
    Serial.print(low);
    Serial.print("..");
    Serial.print(high);
    if (hasGap)
    {
        Serial.print("  gap ");
        Serial.print(gap);
    }
    Serial.println();
}

/* Print one row exactly as it is pasted into the table, so the operator does
 * not have to rebuild the braces and the slot comment by hand */
static void tune_print_row_line(uint8_t slot, const uint16_t *row, const char *comment)
{
    Serial.print("   /* slot ");
    Serial.print(static_cast<int>(slot) + 1);
    Serial.print(" */ { ");
    for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
    {
        Serial.print(row[column]);
        Serial.print(column + 1 < GASPETTO_ADC_COLS ? ", " : " }");
    }
    Serial.print(", /* ");
    Serial.print(comment);
    Serial.println(" */");
}

/* Individual ranges of the five pieces of each type: a piece whose halves
 * are far from its four siblings is the one to inspect for a magnet that
 * moved or an orientation that was not the marked one */
static void tune_print_pieces()
{
    Serial.println("   pieces:");
    for (uint8_t typeSlot = 0; typeSlot < 4; ++typeSlot)
    {
        const uint8_t type  = TUNE_TYPES[typeSlot];
        const uint8_t start = static_cast<uint8_t>(typeSlot * TUNE_PIECES);
        Serial.print("     ");
        tune_print_padded(TUNE_TYPE_HINTS[type], 10);
        for (uint8_t piece = 0; piece < TUNE_PIECES; ++piece)
        {
            const uint8_t index = static_cast<uint8_t>(start + piece);
            Serial.print("  ");
            Serial.print(static_cast<int>(piece) + 1);
            Serial.print(':');
            if (tune_valid[index])
            {
                Serial.print(tune_piece_min[index]);
                Serial.print("..");
                Serial.print(tune_piece_max[index]);
            }
            else
            {
                Serial.print("--");
            }
        }
        Serial.println();
    }
}

static void tune_print_redo_help()
{
    Serial.println("   redo a type: 1 green, 2 yellow, 3 red, 4 blue; q stop");
    Serial.println("--- END TUNE REPORT ---");
}

static void tune_finish()
{
    int32_t type_min[4] = {32767, 32767, 32767, 32767};
    int32_t type_max[4] = {-32768, -32768, -32768, -32768};
    bool allValid       = true;

    tune_partial = false;
    tune_led_set(TuneLed::Off);

    for (uint8_t index = 0; index < TUNE_COUNT; ++index)
    {
        if (!tune_valid[index])
        {
            allValid = false;
            continue;
        }
        const uint8_t group = static_cast<uint8_t>(index / TUNE_PIECES);
        type_min[group]     = tune_piece_min[index] < type_min[group] ? tune_piece_min[index] :
                                                                        type_min[group];
        type_max[group]     = tune_piece_max[index] > type_max[group] ? tune_piece_max[index] :
                                                                        type_max[group];
    }

    Serial.print("\n--- TUNE, slot ");
    Serial.print(static_cast<int>(tune_slot) + 1);
    Serial.println(" ---");
    Serial.print("   empty ");
    Serial.print(tune_empty_min);
    Serial.print("..");
    Serial.print(tune_empty_max);
    Serial.print("  (");
    Serial.print(static_cast<int>(tune_empty_samples));
    Serial.println(" samples)");

    const int32_t maxF  = type_max[0];
    const int32_t minTR = type_min[1];
    const int32_t maxTR = type_max[1];
    const int32_t minLC = type_min[2];
    const int32_t maxLC = type_max[2];
    const int32_t minTL = type_min[3];
    const int32_t gapTR = minTR - maxF;
    const int32_t gapE  = static_cast<int32_t>(tune_empty_min) - maxTR;
    const int32_t gapLC = minLC - static_cast<int32_t>(tune_empty_max);
    const int32_t gapTL = minTL - maxLC;

    tune_print_range("FORWARD", TUNE_TYPE_HINTS[TUNE_TYPES[0]], type_min[0], type_max[0], 0, false);
    tune_print_range("TURN_RIGHT", TUNE_TYPE_HINTS[TUNE_TYPES[1]], minTR, maxTR, gapTR, true);
    tune_print_range("EMPTY", "", tune_empty_min, tune_empty_max, gapE, true);
    tune_print_range("LOOP_CALL", TUNE_TYPE_HINTS[TUNE_TYPES[2]], minLC, maxLC, gapLC, true);
    tune_print_range("TURN_LEFT", TUNE_TYPE_HINTS[TUNE_TYPES[3]], minTL, type_max[3], gapTL, true);

    tune_slot_done[tune_slot] = true;
    tune_slot_fail[tune_slot] = true;

    if (!allValid || gapTR <= 0 || gapE <= 0 || gapLC <= 0 || gapTL <= 0)
    {
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            tune_rows[tune_slot][column] = GASPETTO_ADC_SLOT_THRESHOLDS[tune_slot][column];
        }
        Serial.println("   OVERLAP, no row generated; the compiled row is kept:");
        tune_print_row_line(tune_slot, tune_rows[tune_slot], "compiled");
        tune_print_pieces();
        tune_print_redo_help();
        tune_phase = TunePhase::Done;
        tune_store_save();
        return;
    }

    const uint16_t row[GASPETTO_ADC_COLS] = {
        tune_round5((maxF + minTR) / 2),
        tune_round5((maxTR + static_cast<int32_t>(tune_empty_min)) / 2),
        tune_round5((static_cast<int32_t>(tune_empty_max) + minLC) / 2),
        tune_round5((maxLC + minTL) / 2),
    };

    for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
    {
        tune_rows[tune_slot][column] = row[column];
    }
    tune_slot_fail[tune_slot] = false;

    const int32_t smallest  = gapTR < gapE ? gapTR : gapE;
    const int32_t smallest2 = gapLC < gapTL ? gapLC : gapTL;
    const bool tight = (gapTR < TUNE_MIN_GAP) || (gapE < TUNE_MIN_GAP) || (gapLC < TUNE_MIN_GAP) ||
                       (gapTL < TUNE_MIN_GAP);
    Serial.print("   gap ");
    Serial.print(smallest < smallest2 ? smallest : smallest2);
    if (tight)
    {
        Serial.print("  << tight");
    }
    Serial.println();
    tune_print_row_line(tune_slot, row, tight ? "tuned, tight" : "tuned");

    tune_print_pieces();
    tune_print_redo_help();
    tune_phase = TunePhase::Done;
    tune_store_save();
}

void tune_begin(uint8_t slot)
{
    tune_active     = true;
    tune_phase      = TunePhase::Empty;
    tune_slot       = slot;
    tune_index      = 0;
    tune_position   = 0;
    tune_prompted   = false;
    tune_wait_clear = false;
    tune_partial    = false;
    tune_redo_start = 0;
    tune_redo_end   = 0;
    for (uint8_t index = 0; index < TUNE_COUNT; ++index)
    {
        tune_valid[index] = false;
    }
    tune_empty_min     = 0;
    tune_empty_max     = 0;
    tune_empty_mean    = 0;
    tune_empty_samples = 0;
    tune_plateau_reset();
    tune_window_reset();

    Serial.println("\n--- BEGIN TUNE REPORT ---");
    Serial.print("--- TUNE, slot ");
    Serial.print(static_cast<int>(slot) + 1);
    Serial.println(" ---");
    Serial.println("   pieces 1-5 in order, orientation mark the same");
    tune_led_set(TuneLed::Waiting);
    tune_store_save();
}

bool tune_is_active()
{
    return tune_active;
}

bool tune_session_paused()
{
    tune_store_load();
    return tune_store_resumable && !tune_active;
}

void tune_print_resume_point()
{
    Serial.print("slot ");
    Serial.print(static_cast<int>(tune_slot) + 1);
    if (tune_phase == TunePhase::Empty)
    {
        Serial.print(", empty measurement");
        return;
    }

    const uint8_t type = tune_type(tune_index);
    Serial.print(", ");
    Serial.print(TUNE_TYPE_HINTS[type]);
    Serial.print(' ');
    Serial.print(static_cast<int>(tune_piece(tune_index)) + 1);
    Serial.print("/5, position ");
    Serial.print(static_cast<int>(tune_position));
    Serial.print("/4");
}

void tune_resume()
{
    if (!tune_store_resumable)
    {
        return;
    }

    tune_active     = true;
    tune_prompted   = false;
    tune_wait_clear = false;
    tune_plateau_reset();
    tune_window_reset();
    tune_led_set(TuneLed::Waiting);

    Serial.print("\n--- TUNE resumed, slot ");
    Serial.print(static_cast<int>(tune_slot) + 1);
    Serial.println(" ---");
    Serial.print("   from ");
    tune_print_resume_point();
    Serial.println();
}

void tune_key(char key)
{
    if (!tune_active)
    {
        return;
    }

    if (key == 'q')
    {
        tune_active = false;
        tune_plateau_reset();
        tune_window_reset();
        tune_led_set(TuneLed::Off);
        Serial.println("   tune stopped");
        if (tune_phase != TunePhase::Done)
        {
            tune_store_save();
        }
        tune_print_array();
        return;
    }

    if (key == 'a')
    {
        tune_print_array();
        return;
    }

    if ((key >= '1') && (key <= '4'))
    {
        if (tune_phase != TunePhase::Done)
        {
            Serial.println("   finish the slot before redoing a type");
            return;
        }
        const uint8_t typeSlot = static_cast<uint8_t>(key - '1');
        const uint8_t type     = TUNE_TYPES[typeSlot];
        const uint8_t start    = static_cast<uint8_t>(typeSlot * TUNE_PIECES);
        for (uint8_t index = start; index < (start + TUNE_PIECES); ++index)
        {
            tune_valid[index] = false;
        }
        tune_phase      = TunePhase::Piece;
        tune_index      = start;
        tune_position   = 0;
        tune_partial    = true;
        tune_redo_start = start;
        tune_redo_end   = static_cast<uint8_t>(start + TUNE_PIECES);
        tune_prompted   = false;
        tune_plateau_reset();
        tune_window_reset();
        tune_wait_clear = true;
        tune_led_set(TuneLed::Left);
        Serial.print("   redo ");
        Serial.print(TUNE_TYPE_HINTS[type]);
        Serial.println(" 1/5 to 5/5, the other types are kept");
        tune_store_save();
        return;
    }

    if (key == 'n')
    {
        if (tune_wait_clear)
        {
            Serial.println("   remove the piece first");
            return;
        }
        if (tune_phase == TunePhase::Done)
        {
            Serial.println("   slot complete: b goes back to the last piece");
            return;
        }
        tune_prompted = false;
        tune_plateau_reset();
        tune_window_reset();
        tune_led_set(TuneLed::Waiting);
        if (tune_phase == TunePhase::Piece)
        {
            Serial.println("   current position restarted");
        }
        else
        {
            Serial.println("   empty measurement restarted");
        }
        return;
    }

    if (key == 'b')
    {
        /* Inside a piece, b walks back one corner: the previous capture is
         * redone in place, no piece is invalidated */
        if ((tune_phase == TunePhase::Piece) && (tune_position > 0))
        {
            --tune_position;
            tune_prompted = false;
            tune_plateau_reset();
            tune_window_reset();
            tune_led_set(TuneLed::Waiting);
            Serial.println("   back to the previous corner");
            return;
        }
        if (tune_partial && (tune_phase == TunePhase::Piece) && (tune_index <= tune_redo_start))
        {
            Serial.println("   first piece of this redo: n redoes it");
            return;
        }
        if (tune_phase == TunePhase::Piece)
        {
            if (tune_index > 0)
            {
                --tune_index;
                tune_valid[tune_index] = false;
            }
            else
            {
                tune_phase = TunePhase::Empty;
            }
            tune_position   = 0;
            tune_wait_clear = true;
        }
        else if (tune_phase == TunePhase::Done)
        {
            tune_phase                = TunePhase::Piece;
            tune_index                = TUNE_COUNT - 1;
            tune_position             = 0;
            tune_valid[tune_index]    = false;
            tune_slot_done[tune_slot] = false;
            tune_slot_fail[tune_slot] = false;
            tune_wait_clear           = false;
        }
        else
        {
            Serial.println("   already at the empty measurement");
            return;
        }
        tune_prompted = false;
        tune_plateau_reset();
        tune_window_reset();
        tune_led_set(tune_wait_clear ? TuneLed::Left : TuneLed::Waiting);
        Serial.println("   back to the previous measurement");
        tune_store_save();
        return;
    }

    Serial.println("   tune: n redo, b previous, 1-4 redo a type, a array, q stop");
}

void tune_poll()
{
    if (!tune_active || tune_phase == TunePhase::Done)
    {
        return;
    }

    int16_t mean = 0;
    if (!tune_read_slot(tune_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }

    if (!tune_prompted)
    {
        tune_prompted = true;
        tune_plateau_reset();
        tune_window_reset();

        if (tune_wait_clear)
        {
            tune_led_set(TuneLed::Left);
            Serial.print("   slot ");
            Serial.print(static_cast<int>(tune_slot) + 1);
            Serial.println(": remove the piece, the slot must read empty");
            return;
        }

        tune_led_set(TuneLed::Waiting);

        if (tune_phase == TunePhase::Empty)
        {
            Serial.print("   slot ");
            Serial.print(static_cast<int>(tune_slot) + 1);
            Serial.println(": leave it empty, holding still (2 s)");
        }
        else
        {
            tune_print_position_prompt();
        }
        return;
    }

    /* Wait for the slot to be empty between two pieces, and before going
     * back to the empty measurement */
    if (tune_wait_clear)
    {
        if ((tune_empty_mean != 0) &&
            (tune_gap(mean, tune_empty_mean) >= static_cast<int32_t>(TUNE_PRESENT_DELTA)))
        {
            tune_led_set(TuneLed::Left);
            tune_plateau_reset();
            return;
        }
        tune_wait_clear = false;
        tune_prompted   = false;
        tune_led_set(TuneLed::Waiting);
        return;
    }

    if (tune_phase == TunePhase::Empty)
    {
        if (!tune_window_open)
        {
            tune_plateau_add(mean);
            if (!tune_plateau_stable())
            {
                return;
            }
            tune_window_open = true;
            tune_start       = millis();
            tune_min         = mean;
            tune_max         = mean;
            tune_sum         = mean;
            tune_samples     = 1;
            tune_plateau_reset();
            tune_led_set(TuneLed::Measuring);
            Serial.println("   empty stable: measuring (2 s), keep it clear");
            return;
        }

        tune_min = mean < tune_min ? mean : tune_min;
        tune_max = mean > tune_max ? mean : tune_max;
        tune_sum += mean;
        ++tune_samples;
        if ((millis() - tune_start) < TUNE_EMPTY_MS)
        {
            return;
        }

        tune_empty_min     = static_cast<uint16_t>(tune_min);
        tune_empty_max     = static_cast<uint16_t>(tune_max);
        tune_empty_mean    = static_cast<uint16_t>(tune_sum / tune_samples);
        tune_empty_samples = tune_samples;
        tune_phase         = TunePhase::Piece;
        tune_index         = 0;
        tune_position      = 0;
        tune_prompted      = false;
        Serial.print("   empty ");
        Serial.print(tune_empty_min);
        Serial.print("..");
        Serial.print(tune_empty_max);
        Serial.print("  (");
        Serial.print(static_cast<int>(tune_empty_samples));
        Serial.println(" samples)");
        tune_store_save();
        return;
    }

    /* One stable sample per position: centre, then the four corners. The
     * operator is not on a clock, and each corner is captured before the
     * blink asks for the next one */
    if ((tune_empty_mean != 0) &&
        (tune_gap(mean, tune_empty_mean) < static_cast<int32_t>(TUNE_PRESENT_DELTA)))
    {
        if (tune_present_hinted && !tune_leave_hinted)
        {
            tune_leave_hinted = true;
            Serial.println("   piece left the slot: place it again");
        }
        tune_present_hinted = false;
        tune_led_set(tune_leave_hinted ? TuneLed::Left : TuneLed::Waiting);
        tune_plateau_reset();
        return;
    }
    if (!tune_present_hinted)
    {
        tune_present_hinted = true;
        tune_leave_hinted   = false;
        Serial.println("   piece detected, hold it still");
        tune_led_set(TuneLed::Waiting);
    }
    tune_plateau_add(mean);
    if (!tune_plateau_stable())
    {
        return;
    }

    const int16_t value                          = static_cast<int16_t>(tune_plateau_mean());
    tune_piece_values[tune_index][tune_position] = value;
    tune_plateau_reset();

    if (tune_position == 0)
    {
        Serial.print("   centre ");
        Serial.println(value);
    }
    else
    {
        Serial.print("   corner ");
        Serial.print(static_cast<int>(tune_position));
        Serial.print(' ');
        Serial.println(value);
    }

    if (tune_position < (TUNE_POSITIONS - 1))
    {
        tune_move_animation();
        ++tune_position;
        tune_prompted = false;
        return;
    }

    int16_t low  = tune_piece_values[tune_index][0];
    int16_t high = low;
    int32_t sum  = 0;
    for (uint8_t position = 0; position < TUNE_POSITIONS; ++position)
    {
        const int16_t held = tune_piece_values[tune_index][position];
        low                = held < low ? held : low;
        high               = held > high ? held : high;
        sum += held;
    }
    tune_piece_min[tune_index]  = low;
    tune_piece_max[tune_index]  = high;
    tune_piece_mean[tune_index] = static_cast<int16_t>(sum / TUNE_POSITIONS);
    tune_valid[tune_index]      = true;

    const uint8_t type = tune_type(tune_index);
    Serial.print("   ");
    Serial.print(TUNE_TYPE_HINTS[type]);
    Serial.print(" ");
    Serial.print(static_cast<int>(tune_piece(tune_index)) + 1);
    Serial.print(": centre ");
    Serial.print(tune_piece_values[tune_index][0]);
    Serial.print(", corners ");
    for (uint8_t position = 1; position < TUNE_POSITIONS; ++position)
    {
        Serial.print(tune_piece_values[tune_index][position]);
        if ((position + 1) < TUNE_POSITIONS)
        {
            Serial.print('/');
        }
    }
    Serial.print(" -> ");
    Serial.print(low);
    Serial.print("..");
    Serial.print(high);
    Serial.print("  (");
    Serial.print(static_cast<int>(TUNE_POSITIONS));
    Serial.print(" positions, ");
    Serial.print(static_cast<int>(TUNE_STABLE_COUNT));
    Serial.println(" samples each)");

    if (tune_check_overlap(tune_index))
    {
        tune_overlap_animation();
    }

    ++tune_index;
    if (tune_partial && (tune_index >= tune_redo_end))
    {
        tune_partial = false;
        tune_finish();
        return;
    }
    if (tune_index >= TUNE_COUNT)
    {
        tune_finish();
        return;
    }
    tune_wait_clear = true;
    tune_prompted   = false;
    tune_position   = 0;
    tune_store_save();
}
