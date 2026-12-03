/* Jig mode: measure the pieces once, measure the slots' gain, and derive the
 * per-slot threshold rows from both. The game walks slot by slot and needs
 * the piece in hand to change every time; this walk is type major, so one
 * piece stays in the operator's hand for a whole pass, and it never asks for
 * a keypress: the reading itself says when a piece is in and when it settled.
 *
 * Two quantities only. A piece is characterised by its deviation from the
 * slot's idle level, and a slot by the gain that scales every deviation.
 * Both are ratios, so the rail's own wander cancels instead of being
 * measured: the deviation scales with the supply exactly like the idle it is
 * taken against, which is why the numbers survive a session restart.
 *
 * The scan's warm up pass has no equivalent here and does not need one: a
 * scan compares absolute levels taken minutes apart, so the first pass after
 * a reset reads low by the board's own warm up, while every deviation below
 * is taken against an idle level measured seconds earlier in the same slot.
 * What does need care is the reverse case: a census spread over several
 * minutes would compare readings taken against a stale idle, so the
 * reference slot's idle is re-measured at the start of each type, and the
 * gain pass re-measures it in every slot including the reference one */
#include "hwtest.h"
#include "led_strip.h"

#include <EEPROM.h>

/* Played pieces in campaign order: the 4 mm magnets first, because their
 * larger field gives the best signal to noise and a wrong magnet in that
 * batch shows up within the first minutes */
constexpr uint8_t TUNE_TYPE_COUNT = 4;

static const BoxPieceId JIG_TYPES[TUNE_TYPE_COUNT] = {
    BoxPieceId::FORWARD,
    BoxPieceId::TURN_LEFT,
    BoxPieceId::TURN_RIGHT,
    BoxPieceId::LOOP_CALL,
};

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

/* Ascending class order the threshold table is built on: the row lists the
 * start of each band in this order, so a slot whose measured centres sort
 * differently would silently swap two pieces */
constexpr uint8_t JIG_CLASS_COUNT = 5;

/* Type index of each band in ascending order; 0xFF is the EMPTY band, which
 * has no piece and sits at the slot's own idle level. The bands ascend with
 * the raw reading, and this batch puts the greens at the bottom and the blues
 * at the top, so the order below is the reverse of the historical one and
 * matches BAND_TO_PIECE in piece_decode.h */
static const uint8_t JIG_CLASS_TYPE[JIG_CLASS_COUNT] = {0, 2, 0xFF, 3, 1};

/* Pieces per type, orientations per piece, slots to walk */
constexpr uint8_t JIG_PIECES_PER_TYPE = 5;

/* A type is still usable with fewer than five pieces: a broken one is
 * declared with 'n' and the plan stops asking for it. Three is the floor
 * where a median and a spread still mean something */
constexpr uint8_t JIG_MIN_PIECES = 3;

/* Poses the operator declared unavailable, remembered so the walk finishes
 * instead of asking for them forever */
constexpr uint8_t JIG_MAX_SKIPS    = 32;
constexpr uint8_t JIG_ORIENT_COUNT = 4;
constexpr uint8_t JIG_SLOT_COUNT   = CALIBRATION_SLOT_COUNT;

/* The census happens in one slot; the gain pass walks them all, the
 * reference one included so both ends of the ratio are measured at the same
 * moment */
constexpr uint8_t JIG_REFERENCE_SLOT = 0;

static_assert(JIG_SLOT_COUNT == GASPETTO_ADC_SLOTS, "jig slots must match the shared table");

/* Store keys that are not a type index */
constexpr uint8_t JIG_KEY_SLOT_IDLE = 0xFE; /* idle taken for the gain pass in a slot */

/* Detector thresholds, in counts. The weakest piece reads about 600 counts
 * away from idle, so 200 separates it from an empty slot with margin while
 * still catching a piece landing slightly off centre */
constexpr uint16_t TUNE_PRESENT_DELTA = 200;

/* A plateau is six readings whose span stays inside 40 counts: one reading
 * is a fifteen sample mean already, and 40 counts is under 2 % of the
 * weakest piece, so the window can lock on a reading that drifts by a few
 * counts while the piece settles. A wild reading leaves the window after six
 * polls instead of poisoning it */
constexpr uint8_t TUNE_STABLE_COUNT = 6;
constexpr uint16_t TUNE_STABLE_SPAN = 40;

/* How far a reading may sit from the expected idle and still be accepted as
 * an idle level. A piece left in the slot reads hundreds of counts away, so
 * this refuses it instead of turning a piece into the slot's reference. The
 * slots idle up to 550 counts apart on this board, hence the margin */
constexpr uint16_t JIG_IDLE_PLAUSIBLE = 900;

/* Rejections of the idle before the firmware says what it is waiting for: a
 * silent loop would look like a frozen board */
constexpr uint8_t JIG_IDLE_REJECT_HINT = 10;

/* A new capture in the same slot needs the reading to have moved from the
 * one just recorded. Arming on a return to idle was the first design and it
 * missed the moment a piece is lifted and turned: a reading costs the rail's
 * settle time, so a quick lift is invisible and the walk stalled.
 *
 * The threshold is only slightly above the jitter, which is what two
 * identical placements show (0 to 15 counts). An earlier value of 150
 * confused "the piece did not move" with "the piece rotated and the reading
 * moved by less than 150", which happens whenever the magnet sits close to
 * the sensor's null axis: a 48-count change is a real turn and has to pass.
 *
 * A truly centred magnet reads the same in every orientation and would block
 * forever, so after this many refused polls the capture is taken anyway and
 * the log says only what was observed */
constexpr uint16_t JIG_REARM_DELTA = 30;
constexpr uint8_t JIG_STUCK_POLLS  = 8;

/* A pair of bands closer than this cannot survive the rail's wander and a
 * piece landing a little off: the slot is reported as tight and the sensor's
 * position becomes the lever */
constexpr int32_t JIG_TIGHT_GAP = 300;

/* A slot whose gain sits this far (per mille) from the median is reported:
 * too low and its bands squeeze against the empty one, too high and the
 * strongest piece approaches the sensor's ceiling */
constexpr int32_t JIG_GAIN_SPREAD_PERMILLE = 300;

/* Half-width added for the play in the slot, in per mille of the deviation.
 * The piece can land anywhere within that play, and the field falls with the
 * cube of the distance, so the error is proportional to the deviation, not a
 * fixed count. The 120 comes from the 588-count spread measured over four
 * orientations on a piece reading about 2700: that spread is the full width,
 * so half of it is about 11 %. It stays the floor and the fallback once each
 * slot measures its own play: a short walk must not make the bands thinner
 * than they are today */
constexpr int32_t JIG_PLAY_PERMILLE = 120;

/* Four seconds to touch the four corners and come back: three is too short to
 * cover the slot without rushing, which would understate the spread */
constexpr uint16_t JIG_PLAY_WINDOW_MS = 4000;

/* Empty class half width: twice the rail wander measured on the bench, which
 * is the whole reason the empty band needs to be wider than a few counts */
constexpr uint16_t JIG_EMPTY_HALF = 100;

/* Rotation counts for a type when the four orientations move the reading by
 * more than this: below it the magnet is centred enough that the choice of
 * edge buys nothing, and asking four placements per piece would only waste
 * the operator's time */
constexpr uint16_t JIG_ROTATION_SIGNIFICANT = 50;

/* Pieces used to decide whether rotations matter for the rest of the type */
constexpr uint8_t JIG_ROTATION_PROBE_PIECES = 3;

/* A piece this far from its type's median is worth a look: at the magnet
 * sizes used here it is about the difference between two magnet lengths */
constexpr int32_t JIG_SUSPECT_PERMILLE = 200;

constexpr uint16_t TUNE_ROUND_STEP = 5;

/* No real reading sits below this: clamping the first column here keeps a
 * strong FORWARD piece from being decoded as INVALID when the computed band
 * start lands above it, while a dead sensor still reads under it */
constexpr uint16_t TUNE_FORWARD_FLOOR = 6900;

/* Room for the whole campaign plus redoes: 80 census poses, 20 idles, 20
 * gains and 20 plays, and repeating a placement replaces the capture it
 * supersedes */
constexpr uint16_t JIG_MAX_CAPTURES = 280;

enum class JigKind : uint8_t
{
    Idle,     /* idle level of a slot: the reference every deviation uses */
    Census,   /* one piece, one orientation, in the reference slot */
    Gain,     /* the reference piece in one slot: the slot's gain */
    Play = 4, /* the reference piece walked in one slot: position spread */
};

struct JigCapture
{
    JigKind kind;
    uint8_t type;
    uint8_t piece;
    uint8_t orient;
    uint8_t slot;
    int16_t mean;
    uint16_t ref;
    uint16_t spread; /* max - min over a play, 0 for every other kind */
};

struct JigTarget
{
    JigKind kind;
    uint8_t type;
    uint8_t piece;
    uint8_t orient;
    uint8_t slot;
};

struct JigTypeStats
{
    bool complete;
    int32_t median;   /* deviation of the type at gain 1, counts */
    int32_t maxDev;   /* farthest piece from that median */
    uint8_t refPiece; /* piece closest to the median, carries the gain pass */
    bool rotationMatters;
};

bool jig_active = false;

static JigCapture captures[JIG_MAX_CAPTURES] = {};
static uint16_t capture_count                = 0;
static bool ref_known[JIG_SLOT_COUNT]        = {};
static uint16_t ref_value[JIG_SLOT_COUNT]    = {};

/* Arm state of the detector: a capture drops the arm, and the reading has to
 * move away from the value just recorded before another one is accepted,
 * which covers both lifting the piece and turning it in place */
static bool has_captured      = false;
static int16_t captured_value = 0;
static uint8_t captured_slot  = 0;

/* Force-capture request from the shell, consumed by the next poll: a piece
 * too weak to cross the presence threshold still has to be recordable */
static bool capture_now = false;

/* Play window: not a plateau. The piece is in the slot and moving, so the
 * reading is expected to move; the window keeps the extremes and the mean
 * for a fixed time, and restarts on its own if the piece leaves the slot */
static bool play_active       = false;
static bool play_left_hinted  = false;
static uint32_t play_start_ms = 0;
static int16_t play_min       = 0;
static int16_t play_max       = 0;
static int32_t play_sum       = 0;
static uint16_t play_samples  = 0;
static uint8_t play_slot      = 0;

/* Import mode: whole lines come from the shell, so a campaign restored from a
 * file lands in the same journal. No save happens until the end of the block,
 * otherwise a paste would erase and rewrite the sector every four records */
static bool import_active      = false;
static uint16_t import_records = 0;
static uint16_t import_errors  = 0;

/* Current plateau window: the last few readings, with the oldest dropped as
 * new ones arrive. A plain accumulator was the first design and it never
 * recovered: once one reading widened the span past the tolerance, the oldest
 * extreme stayed in it forever and the capture could not happen again. A
 * window keeps only recent readings, so a piece that drifts while settling
 * locks as soon as it holds still */
static int16_t window[TUNE_STABLE_COUNT] = {};
static uint8_t window_count              = 0;
static uint8_t window_next               = 0;

/* Defined further down: the flash journal needs the store, and the store
 * reports to the journal after every change, so the two refer to each other */
static void jig_rebuild_refs();
static void jig_store_maybe_save();
static void jig_store_load();
static void jig_store_save();

/* Defined with the piece helpers, called by the plan before them */
static uint8_t jig_best_orient(uint8_t type, uint8_t piece);

/* Target on screen, so the prompt is printed only when it changes */
static bool target_printed    = false;
static JigTarget shown_target = {};

static bool analysis_done    = false;
static bool campaign_printed = false;

/* End of the walk: the last auto-save is up to three placements behind, so
 * the operator decides whether to write the tail before the analysis */
static bool save_asked   = false;
static bool save_pending = false;

/* Consecutive refused idle readings, only to explain the wait */
static uint8_t idle_rejects = 0;

/* Two idle measurements of the same slot taken minutes apart should agree to
 * a few tens of counts: the rail wanders by that much, not by hundreds. A
 * larger spread means one of them caught a piece next to the slot or a hand
 * over it, and the deviations of that family are shifted by as much */
constexpr int32_t JIG_IDLE_SUSPECT      = 200;
constexpr uint8_t JIG_MAX_IDLE_PER_SLOT = 12;

/* Consecutive polls where the reading had not moved away from the previous
 * capture: a centred magnet never does, so the guard gives way after a few */
static uint8_t unchanged_polls = 0;

/* Last census piece measured, so 'n' redoes that one and not the piece the
 * prompt has already moved on to */
static bool last_census_valid    = false;
static uint8_t last_census_type  = 0;
static uint8_t last_census_piece = 0;

/* ========================================== */
/* Capture store */
/* ========================================== */

static bool jig_same_key(const JigCapture &capture, JigKind kind, uint8_t type, uint8_t piece,
                         uint8_t orient, uint8_t slot)
{
    return capture.kind == kind && capture.type == type && capture.piece == piece &&
           capture.orient == orient && capture.slot == slot;
}

static const JigCapture *jig_find(JigKind kind, uint8_t type, uint8_t piece, uint8_t orient,
                                  uint8_t slot)
{
    /* Newest wins: a re-placed piece replaces the capture it supersedes */
    for (int32_t index = static_cast<int32_t>(capture_count) - 1; index >= 0; --index)
    {
        if (jig_same_key(captures[index], kind, type, piece, orient, slot))
        {
            return &captures[index];
        }
    }
    return nullptr;
}

static void jig_record(JigKind kind, uint8_t type, uint8_t piece, uint8_t orient, uint8_t slot,
                       int16_t mean, uint16_t ref, uint16_t spread)
{
    if (capture_count >= JIG_MAX_CAPTURES)
    {
        Serial.println("   [store full, clear with 'X']");
        return;
    }

    JigCapture &capture = captures[capture_count++];
    capture.kind        = kind;
    capture.type        = type;
    capture.piece       = piece;
    capture.orient      = orient;
    capture.slot        = slot;
    capture.mean        = mean;
    capture.ref         = ref;
    capture.spread      = spread;

    if (kind == JigKind::Idle)
    {
        ref_known[slot] = true;
        ref_value[slot] = static_cast<uint16_t>(mean);
    }

    save_asked   = false;
    save_pending = false;

    jig_store_maybe_save();
}

struct JigSkip
{
    JigKind kind;
    uint8_t type;
    uint8_t piece;
    uint8_t orient;
    uint8_t slot;
};

static JigSkip skips[JIG_MAX_SKIPS] = {};
static uint8_t skip_count           = 0;

static bool jig_is_skipped(JigKind kind, uint8_t type, uint8_t piece, uint8_t orient, uint8_t slot)
{
    for (uint8_t index = 0; index < skip_count; ++index)
    {
        const JigSkip &skip = skips[index];
        if (skip.kind == kind && skip.type == type && skip.piece == piece &&
            skip.orient == orient && skip.slot == slot)
        {
            return true;
        }
    }
    return false;
}

static void jig_skip_add(JigKind kind, uint8_t type, uint8_t piece, uint8_t orient, uint8_t slot)
{
    if (skip_count >= JIG_MAX_SKIPS)
    {
        Serial.println("   [skip list full]");
        return;
    }

    JigSkip &skip = skips[skip_count++];
    skip.kind     = kind;
    skip.type     = type;
    skip.piece    = piece;
    skip.orient   = orient;
    skip.slot     = slot;

    save_asked   = false;
    save_pending = false;

    jig_store_maybe_save();
}

/* A capture counts as present when it was recorded or explicitly skipped */
static bool jig_missing(JigKind kind, uint8_t type, uint8_t piece, uint8_t orient, uint8_t slot)
{
    return jig_find(kind, type, piece, orient, slot) == nullptr &&
           !jig_is_skipped(kind, type, piece, orient, slot);
}

static uint16_t jig_ref_for(uint8_t slot)
{
    return ref_known[slot] ? ref_value[slot] : 0;
}

static int32_t jig_deviation(const JigCapture *capture)
{
    return static_cast<int32_t>(capture->mean) - static_cast<int32_t>(capture->ref);
}

static int32_t tune_gap(int32_t left, int32_t right)
{
    return left > right ? left - right : right - left;
}

/* The play of a slot, whatever the piece orientation: the fraction only needs
 * the walk's spread and its mean, and a census redone later may name another
 * best pose */
static const JigCapture *jig_find_play(uint8_t slot)
{
    for (uint16_t index = 0; index < capture_count; ++index)
    {
        const JigCapture &capture = captures[index];
        if (capture.kind == JigKind::Play && capture.slot == slot)
        {
            return &capture;
        }
    }
    return nullptr;
}

/* Position allowance of a slot, in per mille of the type's deviation: half
 * the walk's spread over the deviation the reference piece produces there.
 * The 12 % floor keeps a short walk from thinning the bands */
static int32_t jig_play_permille(uint8_t slot)
{
    const JigCapture *play = jig_find_play(slot);
    if (play == nullptr || play->spread == 0)
    {
        return JIG_PLAY_PERMILLE;
    }

    const int32_t deviation = tune_gap(play->mean, play->ref);
    if (deviation == 0)
    {
        return JIG_PLAY_PERMILLE;
    }

    const int32_t permille =
        static_cast<int32_t>((static_cast<int64_t>(play->spread) * 500) / deviation);

    return permille > JIG_PLAY_PERMILLE ? permille : JIG_PLAY_PERMILLE;
}

/* ========================================== */
/* Flash journal */
/* ========================================== */
/* A campaign outlives a reset only if it is on flash, and losing twenty
 * minutes of placement to a stray reset is the whole reason this exists. The
 * part has no EEPROM, so the core emulates one in its last flash page and
 * exposes a RAM buffer: fill() reads the page, buffered writes go to RAM and
 * flush() erases the page and writes the buffer back.
 *
 * That flush erases a 128 kB sector here, about a second, so it does not
 * happen on every capture: a save every few poses bounds what a reset can
 * cost to the last handful of placements, and everything that ends a session
 * (stop, clear, forget a slot, restart a piece) saves straight away */
constexpr uint8_t JIG_STORE_MAGIC_A     = 0x4A; /* 'J' */
constexpr uint8_t JIG_STORE_MAGIC_B     = 0x47; /* 'G' */
constexpr uint8_t JIG_STORE_VERSION     = 1;
constexpr uint16_t JIG_STORE_HEADER     = 8;
constexpr uint8_t JIG_STORE_RECORD_SIZE = 12;
constexpr uint16_t JIG_STORE_CAPACITY   = JIG_MAX_CAPTURES + JIG_MAX_SKIPS;
constexpr uint16_t JIG_STORE_TOTAL = JIG_STORE_HEADER + JIG_STORE_CAPACITY * JIG_STORE_RECORD_SIZE;
constexpr uint8_t JIG_STORE_KIND_SKIP = 3;
constexpr uint8_t JIG_SAVE_EVERY      = 4;

static_assert(JIG_STORE_TOTAL <= E2END + 1, "the journal must fit the emulated EEPROM");

static uint8_t unsaved    = 0;
static bool store_ready   = false;
static bool store_loading = false;

static void jig_store_write_u8(uint16_t position, uint8_t value)
{
    eeprom_buffered_write_byte(position, value);
}

static void jig_store_write_u16(uint16_t position, uint16_t value)
{
    jig_store_write_u8(position, static_cast<uint8_t>(value & 0xFFU));
    jig_store_write_u8(static_cast<uint16_t>(position + 1), static_cast<uint8_t>(value >> 8));
}

static uint8_t jig_store_read_u8(uint16_t position)
{
    return eeprom_buffered_read_byte(position);
}

static uint16_t jig_store_read_u16(uint16_t position)
{
    return static_cast<uint16_t>(
        jig_store_read_u8(position) |
        (static_cast<uint16_t>(jig_store_read_u8(static_cast<uint16_t>(position + 1))) << 8));
}

/* One record covers both a capture and a write-off: the kind byte says which,
 * and byte 5 carries the target kind a write-off applies to */
static void jig_store_write_record(uint16_t index, uint8_t kind, uint8_t type, uint8_t piece,
                                   uint8_t orient, uint8_t slot, uint8_t extra, int16_t mean,
                                   uint16_t ref, uint16_t spread)
{
    const uint16_t base = static_cast<uint16_t>(JIG_STORE_HEADER + index * JIG_STORE_RECORD_SIZE);

    jig_store_write_u8(base, kind);
    jig_store_write_u8(static_cast<uint16_t>(base + 1), type);
    jig_store_write_u8(static_cast<uint16_t>(base + 2), piece);
    jig_store_write_u8(static_cast<uint16_t>(base + 3), orient);
    jig_store_write_u8(static_cast<uint16_t>(base + 4), slot);
    jig_store_write_u8(static_cast<uint16_t>(base + 5), extra);
    jig_store_write_u16(static_cast<uint16_t>(base + 6), static_cast<uint16_t>(mean));
    jig_store_write_u16(static_cast<uint16_t>(base + 8), ref);
    jig_store_write_u16(static_cast<uint16_t>(base + 10), spread);
}

static void jig_store_save()
{
    if (store_loading)
    {
        return;
    }

    uint16_t index = 0;

    jig_store_write_u8(0, JIG_STORE_MAGIC_A);
    jig_store_write_u8(1, JIG_STORE_MAGIC_B);
    jig_store_write_u8(2, JIG_STORE_VERSION);
    jig_store_write_u16(3, static_cast<uint16_t>(capture_count + skip_count));

    for (uint16_t captureIndex = 0; captureIndex < capture_count && index < JIG_STORE_CAPACITY;
         ++captureIndex)
    {
        const JigCapture &capture = captures[captureIndex];
        jig_store_write_record(index++, static_cast<uint8_t>(capture.kind), capture.type,
                               capture.piece, capture.orient, capture.slot, 0, capture.mean,
                               capture.ref, capture.spread);
    }
    for (uint8_t skipIndex = 0; skipIndex < skip_count && index < JIG_STORE_CAPACITY; ++skipIndex)
    {
        const JigSkip &skip = skips[skipIndex];
        jig_store_write_record(index++, JIG_STORE_KIND_SKIP, skip.type, skip.piece, skip.orient,
                               skip.slot, static_cast<uint8_t>(skip.kind), 0, 0, 0);
    }

    /* Blank the rest of the journal: a shorter save must not leave the tail
     * of a longer one behind, since the count alone would not catch it */
    for (; index < JIG_STORE_CAPACITY; ++index)
    {
        jig_store_write_record(index, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0, 0, 0);
    }

    eeprom_buffer_flush();

    unsaved     = 0;
    store_ready = true;

    Serial.print("   [flash ");
    Serial.print(capture_count);
    Serial.println(" captures]");
}

static void jig_store_maybe_save()
{
    if (store_loading || import_active)
    {
        return;
    }
    if (unsaved < 0xFF)
    {
        ++unsaved;
    }
    if (unsaved >= JIG_SAVE_EVERY)
    {
        jig_store_save();
    }
}

static void jig_store_load()
{
    if (store_ready)
    {
        return;
    }
    store_ready = true;

    eeprom_buffer_fill();

    if (jig_store_read_u8(0) != JIG_STORE_MAGIC_A || jig_store_read_u8(1) != JIG_STORE_MAGIC_B ||
        jig_store_read_u8(2) != JIG_STORE_VERSION)
    {
        return; /* blank page, or content from another firmware */
    }

    const uint16_t stored = jig_store_read_u16(3);
    if (stored == 0 || stored > JIG_STORE_CAPACITY)
    {
        return;
    }

    store_loading = true;
    for (uint16_t index = 0; index < stored; ++index)
    {
        const uint16_t base =
            static_cast<uint16_t>(JIG_STORE_HEADER + index * JIG_STORE_RECORD_SIZE);
        const uint8_t kind = jig_store_read_u8(base);

        if (kind == JIG_STORE_KIND_SKIP)
        {
            jig_skip_add(static_cast<JigKind>(jig_store_read_u8(static_cast<uint16_t>(base + 5))),
                         jig_store_read_u8(static_cast<uint16_t>(base + 1)),
                         jig_store_read_u8(static_cast<uint16_t>(base + 2)),
                         jig_store_read_u8(static_cast<uint16_t>(base + 3)),
                         jig_store_read_u8(static_cast<uint16_t>(base + 4)));
        }
        else if (kind <= 4)
        {
            jig_record(static_cast<JigKind>(kind),
                       jig_store_read_u8(static_cast<uint16_t>(base + 1)),
                       jig_store_read_u8(static_cast<uint16_t>(base + 2)),
                       jig_store_read_u8(static_cast<uint16_t>(base + 3)),
                       jig_store_read_u8(static_cast<uint16_t>(base + 4)),
                       static_cast<int16_t>(jig_store_read_u16(static_cast<uint16_t>(base + 6))),
                       jig_store_read_u16(static_cast<uint16_t>(base + 8)),
                       jig_store_read_u16(static_cast<uint16_t>(base + 10)));
        }
    }
    store_loading = false;

    jig_rebuild_refs();

    Serial.print("   resumed ");
    Serial.print(capture_count);
    Serial.print(" captures and ");
    Serial.print(skip_count);
    Serial.println(" write-offs from flash");
}

/* ========================================== */
/* Plan: the first capture still missing */
/* ========================================== */

/* A type stops asking for four orientations once the first few pieces show
 * the rotation does not move the reading by more than the significance
 * threshold; deciding earlier would cost placements, deciding later would
 * cost four times as many */
static bool jig_rotation_matters(uint8_t type)
{
    int32_t lowest  = 0;
    int32_t highest = 0;
    uint8_t pieces  = 0;

    for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE && pieces < JIG_ROTATION_PROBE_PIECES;
         ++piece)
    {
        int32_t pieceLow  = 0;
        int32_t pieceHigh = 0;
        bool any          = false;

        for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
        {
            const JigCapture *capture =
                jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT);
            if (capture == nullptr)
            {
                continue;
            }
            const int32_t dev = jig_deviation(capture);
            if (!any)
            {
                pieceLow  = dev;
                pieceHigh = dev;
                any       = true;
            }
            else
            {
                pieceLow  = dev < pieceLow ? dev : pieceLow;
                pieceHigh = dev > pieceHigh ? dev : pieceHigh;
            }
        }

        if (!any)
        {
            continue; /* skipped or not measured yet: says nothing either way */
        }
        if (pieces == 0)
        {
            lowest  = pieceLow;
            highest = pieceHigh;
        }
        else
        {
            lowest  = pieceLow < lowest ? pieceLow : lowest;
            highest = pieceHigh > highest ? pieceHigh : highest;
        }
        ++pieces;
    }

    if (pieces < 2)
    {
        return true; /* one piece is not a sample: keep asking for four */
    }

    return (highest - lowest) > static_cast<int32_t>(JIG_ROTATION_SIGNIFICANT);
}

static uint8_t jig_orientations_for(uint8_t type)
{
    return jig_rotation_matters(type) ? JIG_ORIENT_COUNT : 1;
}

/* The gain pass uses one piece per type, and always in orientation one: the
 * ratio only needs the same edge at both ends, and tying it to a fixed
 * orientation keeps the plan and the analysis looking up the same key. The
 * piece closest to the type's median is the least likely to sit at a band
 * edge and skew the scaling */
static uint8_t jig_ref_piece(uint8_t type)
{
    int32_t devs[JIG_PIECES_PER_TYPE]    = {};
    uint8_t used                         = 0;
    uint8_t pieceOf[JIG_PIECES_PER_TYPE] = {};

    for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
    {
        const JigCapture *capture = jig_find(JigKind::Census, type, piece, 0, JIG_REFERENCE_SLOT);
        if (capture == nullptr)
        {
            continue;
        }
        devs[used]    = jig_deviation(capture);
        pieceOf[used] = piece;
        ++used;
    }

    if (used == 0)
    {
        return 0;
    }

    for (uint8_t i = 1; i < used; ++i)
    {
        const int32_t held     = devs[i];
        const uint8_t keyPiece = pieceOf[i];
        uint8_t j              = i;
        while (j > 0 && devs[j - 1] > held)
        {
            devs[j]    = devs[j - 1];
            pieceOf[j] = pieceOf[j - 1];
            --j;
        }
        devs[j]    = held;
        pieceOf[j] = keyPiece;
    }

    return pieceOf[used / 2];
}

static bool jig_next_target(JigTarget &target)
{
    /* Census: the reference slot's idle first, then five pieces per type in
     * every orientation still worth asking for. The idle is re-measured per
     * type so a census spread over several minutes never compares a reading
     * against an idle taken ten minutes earlier */
    for (uint8_t type = 0; type < TUNE_TYPE_COUNT; ++type)
    {
        if (jig_missing(JigKind::Idle, type, 0, 0, JIG_REFERENCE_SLOT))
        {
            target = {JigKind::Idle, type, 0, 0, JIG_REFERENCE_SLOT};
            return true;
        }

        const uint8_t orientations = jig_orientations_for(type);
        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            for (uint8_t orient = 0; orient < orientations; ++orient)
            {
                if (jig_missing(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT))
                {
                    target = {JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT};
                    return true;
                }
            }
        }
    }

    /* Slots: one visit each, idle then gain then play. The gain is a property
     * of the sensor's geometry, so one type scales the four the same way and
     * twenty placements are enough instead of eighty. Every slot gets a fresh
     * idle first, the reference one included, so both ends of the ratio are
     * measured in the same pass. The play reuses that idle and walks the
     * reference piece in its marked pose, so the position variance is
     * measured where the game will see it */
    const uint8_t refPiece   = jig_ref_piece(0);
    const uint8_t playOrient = jig_best_orient(0, refPiece);
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        if (jig_missing(JigKind::Idle, JIG_KEY_SLOT_IDLE, 0, 0, slot))
        {
            target = {JigKind::Idle, JIG_KEY_SLOT_IDLE, 0, 0, slot};
            return true;
        }
        if (jig_missing(JigKind::Gain, 0, refPiece, 0, slot))
        {
            target = {JigKind::Gain, 0, refPiece, 0, slot};
            return true;
        }
        if (jig_missing(JigKind::Play, 0, refPiece, playOrient, slot))
        {
            target = {JigKind::Play, 0, refPiece, playOrient, slot};
            return true;
        }
    }

    return false;
}

/* ========================================== */
/* Reading and detector */
/* ========================================== */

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

static void jig_play_reset()
{
    play_active      = false;
    play_left_hinted = false;
    play_start_ms    = 0;
    play_min         = 0;
    play_max         = 0;
    play_sum         = 0;
    play_samples     = 0;
    play_slot        = 0;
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

/* ========================================== */
/* Prompts */
/* ========================================== */

static const char *jig_orientation_hint(uint8_t orient)
{
    switch (orient)
    {
    case 0:
        return "text readable";
    case 1:
        return "text 90 cw";
    case 2:
        return "text upside down";
    default:
        return "text 270 cw";
    }
}

static void jig_print_progress()
{
    uint16_t censusDone = 0;
    uint16_t censusPlan = 0;
    uint16_t gainDone   = 0;
    uint16_t playDone   = 0;

    for (uint8_t type = 0; type < TUNE_TYPE_COUNT; ++type)
    {
        const uint8_t orientations = jig_orientations_for(type);
        censusPlan += static_cast<uint16_t>(JIG_PIECES_PER_TYPE) * orientations;
        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            for (uint8_t orient = 0; orient < orientations; ++orient)
            {
                if (jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT) != nullptr)
                {
                    ++censusDone;
                }
            }
        }
    }
    const uint8_t refPiece   = jig_ref_piece(0);
    const uint8_t playOrient = jig_best_orient(0, refPiece);
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        if (jig_find(JigKind::Gain, 0, refPiece, 0, slot) != nullptr)
        {
            ++gainDone;
        }
        if (jig_find(JigKind::Play, 0, refPiece, playOrient, slot) != nullptr)
        {
            ++playDone;
        }
    }

    Serial.print("   progress: census ");
    Serial.print(censusDone);
    Serial.print('/');
    Serial.print(censusPlan);
    Serial.print(", gains ");
    Serial.print(gainDone);
    Serial.print('/');
    Serial.print(JIG_SLOT_COUNT);
    Serial.print(", plays ");
    Serial.print(playDone);
    Serial.print('/');
    Serial.print(JIG_SLOT_COUNT);
    Serial.println("   [q stop, d dump]");
}

static void jig_print_target(const JigTarget &target)
{
    Serial.println();

    switch (target.kind)
    {
    case JigKind::Idle:
        Serial.print("   [idle] slot ");
        Serial.print(static_cast<int>(target.slot) + 1);
        if (target.type != JIG_KEY_SLOT_IDLE)
        {
            Serial.print(" before ");
            Serial.print(TUNE_TYPE_HINTS[target.type]);
        }
        Serial.println(": leave it empty, holding still");
        break;

    case JigKind::Census: {
        Serial.print("   [census] ");
        Serial.print(TUNE_TYPE_HINTS[target.type]);
        Serial.print(", piece ");
        Serial.print(static_cast<int>(target.piece) + 1);
        Serial.print('/');
        Serial.print(JIG_PIECES_PER_TYPE);
        Serial.print(", orientation ");
        Serial.print(static_cast<int>(target.orient) + 1);
        Serial.print('/');
        Serial.print(jig_orientations_for(target.type));
        Serial.print(" (");
        Serial.print(jig_orientation_hint(target.orient));
        Serial.print(") in slot ");
        Serial.print(JIG_REFERENCE_SLOT + 1);
        Serial.println(": place it");
        break;
    }

    case JigKind::Gain: {
        Serial.print("   [gain] slot ");
        Serial.print(static_cast<int>(target.slot) + 1);
        Serial.print('/');
        Serial.print(JIG_SLOT_COUNT);
        Serial.print(": empty first, then ");
        Serial.print(TUNE_TYPE_HINTS[0]);
        Serial.print(", piece ");
        Serial.print(static_cast<int>(target.piece) + 1);
        Serial.println(" (text readable)");
        break;
    }

    case JigKind::Play: {
        Serial.print("   [play] slot ");
        Serial.print(static_cast<int>(target.slot) + 1);
        Serial.print('/');
        Serial.print(JIG_SLOT_COUNT);
        Serial.print(": ");
        Serial.print(TUNE_TYPE_HINTS[0]);
        Serial.print(", piece ");
        Serial.print(static_cast<int>(target.piece) + 1);
        Serial.print(" (");
        Serial.print(jig_orientation_hint(target.orient));
        Serial.println("): keep the marked edge, hold it still to start");
        Serial.print("            then walk it around the four corners for ");
        Serial.print(JIG_PLAY_WINDOW_MS / 1000);
        Serial.println(" s");
        break;
    }
    }

    jig_print_progress();
}

/* Which edge of the piece to paint, from the orientation that won. The
 * analysis names the winning pose as "text upside down"; that is not an
 * instruction anybody can act on, so the edge is named relative to the text
 * itself, which the operator can always read at a glance */
static const char *jig_mark_edge_hint(uint8_t orient)
{
    switch (orient)
    {
    case 0:
        return "paint the edge at the top of the text";
    case 1:
        return "paint the edge at the left of the text";
    case 2:
        return "paint the edge at the bottom of the text";
    default:
        return "paint the edge at the right of the text";
    }
}

/* ========================================== */
/* Analysis */
/* ========================================== */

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

static void jig_sort(int32_t *values, uint8_t count)
{
    for (uint8_t i = 1; i < count; ++i)
    {
        const int32_t held = values[i];
        uint8_t j          = i;
        while (j > 0 && values[j - 1] > held)
        {
            values[j] = values[j - 1];
            --j;
        }
        values[j] = held;
    }
}

static int32_t jig_median(const int32_t *sorted, uint8_t count)
{
    return count == 0 ? 0 : sorted[count / 2];
}

/* Deviation of one piece, taking the orientation closest to the type's
 * centre: an off-centre magnet reads differently a quarter turn apart, and
 * the edge the operator marks is exactly that best orientation */
static bool jig_piece_deviation(uint8_t type, uint8_t piece, int32_t centre, int32_t &deviation)
{
    bool any        = false;
    int32_t best    = 0;
    int32_t bestGap = 0;

    for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
    {
        const JigCapture *capture =
            jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT);
        if (capture == nullptr)
        {
            continue;
        }
        const int32_t dev = jig_deviation(capture);
        const int32_t gap = tune_gap(dev, centre);
        if (!any || gap < bestGap)
        {
            best    = dev;
            bestGap = gap;
            any     = true;
        }
    }

    deviation = best;
    return any;
}

/* Best marked orientation of one piece: the pose whose deviation sits
 * closest to the piece's own representative deviation, the same choice the
 * analysis prints with the edge to paint. The play walks the piece in that
 * pose, so the position variance is measured in the pose the game uses */
static uint8_t jig_best_orient(uint8_t type, uint8_t piece)
{
    int32_t all[JIG_PIECES_PER_TYPE * JIG_ORIENT_COUNT] = {};
    uint8_t count                                       = 0;

    for (uint8_t other = 0; other < JIG_PIECES_PER_TYPE; ++other)
    {
        for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
        {
            const JigCapture *capture =
                jig_find(JigKind::Census, type, other, orient, JIG_REFERENCE_SLOT);
            if (capture != nullptr)
            {
                all[count++] = jig_deviation(capture);
            }
        }
    }
    if (count == 0)
    {
        return 0;
    }

    jig_sort(all, count);
    const int32_t centre = jig_median(all, count);

    int32_t dev = 0;
    if (!jig_piece_deviation(type, piece, centre, dev))
    {
        return 0;
    }

    uint8_t best    = 0;
    int32_t bestGap = 0;
    bool known      = false;

    for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
    {
        const JigCapture *capture =
            jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT);
        if (capture == nullptr)
        {
            continue;
        }
        const int32_t gap = tune_gap(jig_deviation(capture), dev);
        if (!known || gap < bestGap)
        {
            best    = orient;
            bestGap = gap;
            known   = true;
        }
    }

    return best;
}

static void jig_analyse_pieces(JigTypeStats *stats)
{
    Serial.println("\n--- PIECE ANALYSIS (reference slot 1) ---");

    for (uint8_t type = 0; type < TUNE_TYPE_COUNT; ++type)
    {
        int32_t all[JIG_PIECES_PER_TYPE * JIG_ORIENT_COUNT] = {};
        uint8_t allCount                                    = 0;

        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
            {
                const JigCapture *capture =
                    jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT);
                if (capture == nullptr)
                {
                    continue;
                }
                all[allCount++] = jig_deviation(capture);
            }
        }

        /* Pieces actually measured: a broken one is declared with 'n', so a
         * type can be complete with fewer than five and still give a median */
        uint8_t piecesSeen = 0;
        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
            {
                if (jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT) != nullptr)
                {
                    ++piecesSeen;
                    break;
                }
            }
        }

        stats[type].complete        = piecesSeen >= JIG_MIN_PIECES;
        stats[type].rotationMatters = jig_rotation_matters(type);

        Serial.print("  ");
        Serial.print(TUNE_TYPE_HINTS[type]);
        Serial.print("  ");
        Serial.print(piecesSeen);
        Serial.print('/');
        Serial.print(JIG_PIECES_PER_TYPE);
        Serial.print(" pieces  as ");
        Serial.print(scan_label_name(static_cast<int>(JIG_TYPES[type])));

        if (!stats[type].complete)
        {
            Serial.println("  [INCOMPLETE]");
            continue;
        }

        jig_sort(all, allCount);
        const int32_t centre = jig_median(all, allCount);

        int32_t pieceDev[JIG_PIECES_PER_TYPE] = {};
        uint8_t used                          = 0;
        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            int32_t dev = 0;
            if (jig_piece_deviation(type, piece, centre, dev))
            {
                pieceDev[used++] = dev;
            }
        }

        jig_sort(pieceDev, used);
        const int32_t median = jig_median(pieceDev, used);

        int32_t maxDev = 0;
        for (uint8_t index = 0; index < used; ++index)
        {
            const int32_t gap = tune_gap(pieceDev[index], median);
            maxDev            = gap > maxDev ? gap : maxDev;
        }

        stats[type].median   = median;
        stats[type].maxDev   = maxDev;
        stats[type].refPiece = jig_ref_piece(type);

        Serial.print("  median ");
        if (median >= 0)
        {
            Serial.print('+');
        }
        Serial.print(median);
        Serial.print(" spread ");
        Serial.print(maxDev);
        Serial.print(" rotation ");
        Serial.println(stats[type].rotationMatters ? "matters" : "irrelevant");

        const int32_t magnitude = tune_gap(median, 0);
        const int32_t suspect   = (magnitude * JIG_SUSPECT_PERMILLE) / 1000;

        for (uint8_t piece = 0; piece < JIG_PIECES_PER_TYPE; ++piece)
        {
            int32_t dev = 0;
            if (!jig_piece_deviation(type, piece, centre, dev))
            {
                continue;
            }
            const int32_t gap  = tune_gap(dev, median);
            uint8_t bestOrient = 0;
            int32_t bestGap    = 0;
            bool orientKnown   = false;
            int32_t orientLow  = 0;
            int32_t orientHigh = 0;

            for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
            {
                const JigCapture *capture =
                    jig_find(JigKind::Census, type, piece, orient, JIG_REFERENCE_SLOT);
                if (capture == nullptr)
                {
                    continue;
                }
                const int32_t orientDev = jig_deviation(capture);
                const int32_t orientGap = tune_gap(orientDev, dev);
                if (!orientKnown)
                {
                    orientLow  = orientDev;
                    orientHigh = orientDev;
                }
                else
                {
                    orientLow  = orientDev < orientLow ? orientDev : orientLow;
                    orientHigh = orientDev > orientHigh ? orientDev : orientHigh;
                }
                if (!orientKnown || orientGap < bestGap)
                {
                    bestOrient  = orient;
                    bestGap     = orientGap;
                    orientKnown = true;
                }
            }

            Serial.print("    piece ");
            Serial.print(static_cast<int>(piece) + 1);
            Serial.print(" dev ");
            if (dev >= 0)
            {
                Serial.print('+');
            }
            Serial.print(dev);
            /* What the rotation actually bought on this piece: the log no
             * longer claims a magnet is centred, this is the measurement that
             * says whether it is */
            Serial.print(" rotation spread ");
            Serial.print(orientHigh - orientLow);
            Serial.print(" mark: ");
            Serial.print(jig_orientation_hint(bestOrient));
            Serial.print(", ");
            Serial.print(jig_mark_edge_hint(bestOrient));
            if (gap > suspect)
            {
                Serial.print("  << off the median by ");
                Serial.print(gap);
                Serial.print(", check the magnet");
            }
            Serial.println();
        }

        Serial.print("    gain piece: ");
        Serial.print(static_cast<int>(stats[type].refPiece) + 1);
        Serial.println();
    }
}

/* The table's column order is a convention the production decode relies on:
 * FORWARD < TURN_RIGHT < EMPTY < LOOP_CALL < TURN_LEFT. A piece built with
 * the other pole lands on the wrong side of the idle, and every slot would
 * then be reported as an overlap without ever saying why */
static bool jig_order_ok(const JigTypeStats *stats)
{
    for (uint8_t type = 0; type < TUNE_TYPE_COUNT; ++type)
    {
        if (!stats[type].complete)
        {
            return false;
        }
    }

    return (stats[0].median < stats[2].median) && (stats[2].median < 0) && (stats[3].median > 0) &&
           (stats[1].median > stats[3].median);
}

static void jig_print_order(const JigTypeStats *stats)
{
    int32_t sorted[TUNE_TYPE_COUNT] = {};
    uint8_t order[TUNE_TYPE_COUNT]  = {};

    for (uint8_t type = 0; type < TUNE_TYPE_COUNT; ++type)
    {
        sorted[type] = stats[type].median;
        order[type]  = type;
    }

    for (uint8_t i = 1; i < TUNE_TYPE_COUNT; ++i)
    {
        const int32_t held    = sorted[i];
        const uint8_t heldKey = order[i];
        uint8_t j             = i;
        while (j > 0 && sorted[j - 1] > held)
        {
            sorted[j] = sorted[j - 1];
            order[j]  = order[j - 1];
            --j;
        }
        sorted[j] = held;
        order[j]  = heldKey;
    }

    Serial.println("\n--- CANONICAL ORDER CHECK ---");
    Serial.print("  measured, ascending: ");
    for (uint8_t i = 0; i < TUNE_TYPE_COUNT; ++i)
    {
        Serial.print(TUNE_TYPE_HINTS[order[i]]);
        Serial.print(" as ");
        Serial.print(scan_label_name(static_cast<int>(JIG_TYPES[order[i]])));
        Serial.print('(');
        if (sorted[i] >= 0)
        {
            Serial.print('+');
        }
        Serial.print(sorted[i]);
        Serial.print(')');
        Serial.print(i + 1 < TUNE_TYPE_COUNT ? "  " : "");
    }
    Serial.println();
    Serial.println("  expected           : TURN_LEFT < LOOP_CALL < EMPTY < TURN_RIGHT < FORWARD");
    Serial.println("  >> two families sit on the wrong side of the idle for this table.");
    Serial.println("     Swap the labels of the reversed pair, or flip their magnets.");
    Serial.println("     No rows are emitted until the measured order matches.");
}

/* Which piece the gain pass actually used, read back from the records. The
 * ratio only needs the same piece at both ends, so the analysis must follow
 * the captures rather than the piece the census happens to name: redo the
 * census, the named piece changes, and a lookup keyed to it would orphan a
 * gain pass that is still perfectly valid */
static bool jig_gain_piece(uint8_t &piece)
{
    for (uint16_t index = 0; index < capture_count; ++index)
    {
        if (captures[index].kind == JigKind::Gain)
        {
            piece = captures[index].piece;
            return true;
        }
    }
    return false;
}

/* Gain of a slot in thousandths: the same piece's deviation in that slot over
 * its deviation in the reference slot, both measured in the gain pass with
 * their own idle. Returns 0 when either end is missing */
static int32_t jig_gain_milli(uint8_t slot, uint8_t refPiece)
{
    const JigCapture *base = jig_find(JigKind::Gain, 0, refPiece, 0, JIG_REFERENCE_SLOT);
    if (base == nullptr)
    {
        return 0;
    }
    const int32_t baseDev = jig_deviation(base);
    if (baseDev == 0)
    {
        return 0;
    }

    const JigCapture *capture = jig_find(JigKind::Gain, 0, refPiece, 0, slot);
    if (capture == nullptr)
    {
        return 0;
    }
    return static_cast<int32_t>((static_cast<int64_t>(jig_deviation(capture)) * 1000) / baseDev);
}

static void jig_emit_rows(const JigTypeStats *stats)
{
    uint16_t rows[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS];
    uint16_t calibrated = 0;
    uint8_t refPiece    = stats[0].refPiece;

    /* Follow the gain pass rather than the census: a census redone after a
     * piece is re-glued names a different reference, and the gains already
     * measured stay valid because the ratio uses one piece at both ends */
    if (jig_gain_piece(refPiece))
    {
        Serial.print("\n   gain pass measured with ");
        Serial.print(TUNE_TYPE_HINTS[0]);
        Serial.print(" piece ");
        Serial.println(static_cast<int>(refPiece) + 1);
    }

    /* Seed from the compiled table: a slot the run could not trust keeps the
     * row it already had instead of dropping to a row of zeros */
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            rows[slot][column] = GASPETTO_ADC_SLOT_THRESHOLDS[slot][column];
        }
    }

    /* Gains first: the verification sheet targets the median gain, so the
     * rows cannot all be built before it is known */
    int32_t gains[JIG_SLOT_COUNT]       = {};
    int32_t sortedGains[JIG_SLOT_COUNT] = {};
    uint8_t gainCount                   = 0;
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        gains[slot] = jig_gain_milli(slot, refPiece);
        if (gains[slot] != 0)
        {
            sortedGains[gainCount++] = gains[slot];
        }
    }
    jig_sort(sortedGains, gainCount);
    const int32_t medianGain = jig_median(sortedGains, gainCount);

    /* Play fractions: each slot's own walk, and the median to tell a slot
     * that reads far more position-sensitive than the others */
    int32_t playPermille[JIG_SLOT_COUNT] = {};
    int32_t sortedPlays[JIG_SLOT_COUNT]  = {};
    uint8_t playCount                    = 0;
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        playPermille[slot] = jig_play_permille(slot);
        if (jig_find_play(slot) != nullptr)
        {
            sortedPlays[playCount++] = playPermille[slot];
        }
    }
    jig_sort(sortedPlays, playCount);
    const int32_t medianPlay = jig_median(sortedPlays, playCount);

    bool flagged[JIG_SLOT_COUNT] = {};
    bool gainOff[JIG_SLOT_COUNT] = {};
    bool playOff[JIG_SLOT_COUNT] = {};
    bool overlap[JIG_SLOT_COUNT] = {};
    bool tight[JIG_SLOT_COUNT]   = {};

    Serial.println("\n--- SLOT GAINS ---");

    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        const uint16_t ref = jig_ref_for(slot);
        const int32_t gain = gains[slot];

        Serial.print("  slot ");
        if (slot < 9)
        {
            Serial.print(' ');
        }
        Serial.print(static_cast<int>(slot) + 1);
        Serial.print("  ref ");
        Serial.print(ref);
        Serial.print("  gain ");
        Serial.print(gain / 1000);
        Serial.print('.');
        Serial.print((gain % 1000) / 10);
        Serial.print("  play ");
        Serial.print(playPermille[slot] / 10);
        Serial.print('.');
        Serial.print(playPermille[slot] % 10);
        Serial.print("%  ");

        if (ref == 0 || gain == 0 || !stats[0].complete)
        {
            Serial.println("[NO DATA, compiled row kept]");
            continue;
        }

        int32_t centre[JIG_CLASS_COUNT] = {};
        int32_t half[JIG_CLASS_COUNT]   = {};

        for (uint8_t cls = 0; cls < JIG_CLASS_COUNT; ++cls)
        {
            const uint8_t type = JIG_CLASS_TYPE[cls];
            if (type == 0xFF)
            {
                centre[cls] = ref;
                half[cls]   = JIG_EMPTY_HALF;
                continue;
            }
            if (!stats[type].complete)
            {
                centre[cls] = ref;
                half[cls]   = 0;
                continue;
            }
            /* The play adds its share to the half width. A piece can land
             * anywhere within the slot's play, and the field error that
             * follows is proportional to the deviation, so the allowance
             * scales with it instead of being a fixed count */
            const int32_t play = static_cast<int32_t>(
                (static_cast<int64_t>(tune_gap(stats[type].median, 0)) * playPermille[slot]) /
                1000);

            centre[cls] =
                static_cast<int32_t>(ref) +
                static_cast<int32_t>((static_cast<int64_t>(stats[type].median) * gain) / 1000);
            half[cls] = static_cast<int32_t>(
                (static_cast<int64_t>(stats[type].maxDev + play) * gain) / 1000);
        }

        /* The bands must ascend in the canonical order and must not touch:
         * either failure means this slot cannot separate the pieces, and a
         * row guessed there would invent a piece that is not in the box */
        bool usable      = true;
        int32_t smallest = 0;
        for (uint8_t cls = 1; cls < JIG_CLASS_COUNT; ++cls)
        {
            const int32_t gap = (centre[cls] - half[cls]) - (centre[cls - 1] + half[cls - 1]);
            if (gap <= 0)
            {
                usable = false;
                break;
            }
            if (cls == 1 || gap < smallest)
            {
                smallest = gap;
            }
        }
        /* A wide play or a gain clearly off the others is bench work, not a
         * threshold: the sheet names the gesture. The overlap case keeps its
         * own line because no threshold can separate the pieces there */
        gainOff[slot] = (medianGain != 0) &&
                        (tune_gap(gain, medianGain) * 1000 > medianGain * JIG_GAIN_SPREAD_PERMILLE);
        playOff[slot] =
            (medianPlay != 0) && (jig_find_play(slot) != nullptr) &&
            (playPermille[slot] * 1000 > medianPlay * (1000 + JIG_GAIN_SPREAD_PERMILLE));

        if (!usable)
        {
            overlap[slot] = true;
            flagged[slot] = true;
            Serial.println("[OVERLAP, compiled row kept]");
            continue;
        }

        tight[slot] = smallest < JIG_TIGHT_GAP;
        if (tight[slot] || gainOff[slot] || playOff[slot])
        {
            flagged[slot] = true;
        }

        uint16_t row[GASPETTO_ADC_COLS] = {};
        row[0]                          = tune_round5(centre[0] - half[0]);
        if (row[0] > TUNE_FORWARD_FLOOR)
        {
            row[0] = TUNE_FORWARD_FLOOR;
        }
        for (uint8_t cls = 1; cls < JIG_CLASS_COUNT; ++cls)
        {
            row[cls] =
                tune_round5(((centre[cls - 1] + half[cls - 1]) + (centre[cls] - half[cls])) / 2);
        }
        row[GASPETTO_ADC_COLS - 1] = 0xFFFFU;

        bool monotonic = true;
        for (uint8_t column = 1; column < GASPETTO_ADC_COLS - 1; ++column)
        {
            if (row[column] <= row[column - 1])
            {
                monotonic = false;
                break;
            }
        }
        if (!monotonic)
        {
            Serial.println("[BAD ORDER, compiled row kept]");
            continue;
        }

        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            rows[slot][column] = row[column];
        }
        ++calibrated;

        Serial.print("smallest gap ");
        Serial.print(smallest);
        Serial.print("  { ");
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            Serial.print(row[column]);
            Serial.print(column + 1 < GASPETTO_ADC_COLS ? ", " : " }");
        }
        if (flagged[slot])
        {
            Serial.print("  << tight or weak: see the sheet");
        }
        Serial.println();
    }

    Serial.print("\n   computed slots: ");
    Serial.print(calibrated);
    Serial.print('/');
    Serial.println(JIG_SLOT_COUNT);

    /* Verification sheet: only the slots that need bench work, and only the
     * target value. The target uses the median gain, not the slot's own, so
     * it names the reading to aim for instead of describing the fault: with
     * the slot's own gain the sheet would always agree with what is read,
     * and moving the sensor would have no visible goal */
    Serial.println("\n--- VERIFICATION SHEET (targets at the median gain) ---");
    if (medianGain == 0)
    {
        Serial.println("   no gain pass in this run: nothing to verify");
    }
    else
    {
        bool anyFlagged = false;

        Serial.print("   median gain ");
        Serial.print(medianGain / 1000);
        Serial.print('.');
        Serial.println((medianGain % 1000) / 10);

        for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
        {
            if (!flagged[slot])
            {
                continue;
            }
            anyFlagged = true;

            const uint16_t ref = jig_ref_for(slot);

            Serial.print("  slot ");
            if (slot < 9)
            {
                Serial.print(' ');
            }
            Serial.print(static_cast<int>(slot) + 1);
            Serial.print("  gain ");
            Serial.print(gains[slot] / 1000);
            Serial.print('.');
            Serial.print((gains[slot] % 1000) / 10);
            Serial.print("  ");
            if (gains[slot] == 0)
            {
                Serial.println("no gain measured");
                continue;
            }
            if (gainOff[slot] && gains[slot] < medianGain)
            {
                Serial.println("reads low: bring the sensor closer");
            }
            else if (gainOff[slot] && gains[slot] > medianGain)
            {
                Serial.println("reads high: move the sensor away");
            }
            else
            {
                Serial.println("gain is fine");
            }

            Serial.print("            play ");
            Serial.print(playPermille[slot] / 10);
            Serial.print('.');
            Serial.print(playPermille[slot] % 10);
            Serial.print("%");
            if (playOff[slot])
            {
                Serial.print("  << position range wide: centre the sensor in the slot");
            }
            if (overlap[slot])
            {
                Serial.print("  << bands overlap: the pieces are too close here");
            }
            if (tight[slot] && !overlap[slot])
            {
                Serial.print("  << bands tight: pieces close, or play still wide");
            }
            Serial.println();

            Serial.print("            idle ");
            Serial.print(ref);
            for (uint8_t cls = 0; cls < JIG_CLASS_COUNT; ++cls)
            {
                const uint8_t type = JIG_CLASS_TYPE[cls];
                int32_t centre     = static_cast<int32_t>(ref);
                int32_t half       = JIG_EMPTY_HALF;

                if (type != 0xFF && stats[type].complete)
                {
                    const int32_t play = static_cast<int32_t>(
                        (static_cast<int64_t>(tune_gap(stats[type].median, 0)) *
                         playPermille[slot]) /
                        1000);
                    centre = static_cast<int32_t>(ref) +
                             static_cast<int32_t>(
                                 (static_cast<int64_t>(stats[type].median) * medianGain) / 1000);
                    half   = static_cast<int32_t>(
                        (static_cast<int64_t>(stats[type].maxDev + play) * medianGain) / 1000);
                }

                Serial.print(" | ");
                if (type == 0xFF)
                {
                    Serial.print("EMPTY");
                }
                else
                {
                    Serial.print(scan_label_name(static_cast<int>(JIG_TYPES[type])));
                    Serial.print('/');
                    Serial.print(TUNE_TYPE_HINTS[type]);
                }
                Serial.print(' ');
                Serial.print(centre);
                Serial.print(" +-");
                Serial.print(half);
            }
            Serial.println();
        }

        if (!anyFlagged)
        {
            Serial.println("   every slot is inside its margins");
        }
    }

    Serial.println("\n--- GENERATED PER-SLOT ROWS ---");
    Serial.println("/* --- BEGIN GENERATED PER-SLOT ROWS --- */");
    Serial.println("static const uint16_t "
                   "GASPETTO_ADC_SLOT_THRESHOLDS[GASPETTO_ADC_SLOTS][GASPETTO_ADC_COLS] = {");
    for (uint8_t slot = 0; slot < GASPETTO_ADC_SLOTS; ++slot)
    {
        Serial.print("    /* slot ");
        Serial.print(static_cast<int>(slot) + 1);
        Serial.print(" */ { ");
        for (uint8_t column = 0; column < GASPETTO_ADC_COLS; ++column)
        {
            Serial.print(rows[slot][column]);
            Serial.print(column + 1 < GASPETTO_ADC_COLS ? ", " : " }");
        }
        Serial.println(",");
    }
    Serial.println("};");
    Serial.println("/* --- END GENERATED PER-SLOT ROWS --- */");
}

/* Every idle measurement grouped by slot, with its distance to that slot's
 * median. Two measurements of one slot minutes apart that disagree by
 * hundreds of counts cannot both be true, so this is where a bad reference
 * shows up before it has quietly shifted a whole family */
static void jig_print_idle_history()
{
    bool any = false;

    Serial.println("\n--- IDLE HISTORY (counts, deltas to the slot median) ---");

    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        int32_t values[JIG_MAX_IDLE_PER_SLOT] = {};
        int32_t sorted[JIG_MAX_IDLE_PER_SLOT] = {};
        uint8_t count                         = 0;

        for (uint16_t index = 0; index < capture_count && count < JIG_MAX_IDLE_PER_SLOT; ++index)
        {
            const JigCapture &capture = captures[index];
            if (capture.kind == JigKind::Idle && capture.slot == slot)
            {
                values[count] = capture.mean;
                sorted[count] = capture.mean;
                ++count;
            }
        }

        if (count < 2)
        {
            continue; /* a single measurement has nothing to disagree with */
        }
        any = true;

        jig_sort(sorted, count);
        const int32_t median = jig_median(sorted, count);

        Serial.print("  slot ");
        if (slot < 9)
        {
            Serial.print(' ');
        }
        Serial.print(static_cast<int>(slot) + 1);
        Serial.print("  median ");
        Serial.print(median);
        Serial.print("  ");
        for (uint8_t index = 0; index < count; ++index)
        {
            const int32_t delta = values[index] - median;
            if (delta >= 0)
            {
                Serial.print('+');
            }
            Serial.print(delta);
            if (tune_gap(values[index], median) > JIG_IDLE_SUSPECT)
            {
                Serial.print(" <<");
            }
            Serial.print(index + 1 < count ? ", " : "");
        }
        Serial.println();
    }

    if (!any)
    {
        Serial.println("   no slot was measured more than once");
    }
}

static void jig_analyse()
{
    JigTypeStats stats[TUNE_TYPE_COUNT] = {};

    jig_print_idle_history();
    jig_analyse_pieces(stats);

    if (!jig_order_ok(stats))
    {
        jig_print_order(stats);
        analysis_done = true;
        jig_print_help();
        return;
    }

    jig_emit_rows(stats);

    /* The block is the campaign's only backup: print it once when the run
     * completes, and on demand with 'e' after that */
    if (!campaign_printed)
    {
        jig_print_campaign();
        campaign_printed = true;
    }

    analysis_done = true;
    Serial.println("\n   'j' reprints, 'd' dumps the captures, 'X' clears and restarts");
    jig_print_help();
}

/* ========================================== */
/* Shell entry points */
/* ========================================== */

/* The whole key list, printed by the shell's help and by '?' inside the
 * mode: one source, so a new key cannot show up in one and not the other */
void jig_print_help()
{
    Serial.println("   jig:   j = start or resume the piece census and the slot gains");
    Serial.println("          SPACE = force a capture (a settled plateau is still required)");
    Serial.println("          d = dump every capture, one line each");
    Serial.println("          e = print the campaign block for archiving");
    Serial.println("          n = restart the piece just measured (its poses are dropped)");
    Serial.println("          b = undo the last capture, its pose comes back on screen");
    Serial.println("          q or x = stop the walk, captures kept in RAM");
    Serial.println("          N = write off the piece on screen: broken or lost, it takes four");
    Serial.println("          X = clear the captures and stop");
    Serial.println("          19k = forget slot 19, so the plan asks for it again");
    Serial.println("          ? = this help");
}

void jig_dump_captures()
{
    Serial.print("\n--- JIG CAPTURES (");
    Serial.print(capture_count);
    Serial.println(") ---");

    for (uint16_t index = 0; index < capture_count; ++index)
    {
        const JigCapture &capture = captures[index];
        switch (capture.kind)
        {
        case JigKind::Idle:
            Serial.print("  idle   slot ");
            Serial.print(static_cast<int>(capture.slot) + 1);
            Serial.print(" ref ");
            Serial.print(capture.ref);
            Serial.print(" mean ");
            Serial.println(capture.mean);
            break;
        case JigKind::Census:
            Serial.print("  census ");
            Serial.print(TUNE_TYPE_HINTS[capture.type]);
            Serial.print(" piece ");
            Serial.print(static_cast<int>(capture.piece) + 1);
            Serial.print(" orient ");
            Serial.print(static_cast<int>(capture.orient) + 1);
            Serial.print(" dev ");
            Serial.print(jig_deviation(&capture));
            Serial.print(" ref ");
            Serial.println(capture.ref);
            break;
        case JigKind::Gain:
            Serial.print("  gain   slot ");
            Serial.print(static_cast<int>(capture.slot) + 1);
            Serial.print(" piece ");
            Serial.print(static_cast<int>(capture.piece) + 1);
            Serial.print(" dev ");
            Serial.print(jig_deviation(&capture));
            Serial.print(" ref ");
            Serial.println(capture.ref);
            break;
        case JigKind::Play:
            Serial.print("  play   slot ");
            Serial.print(static_cast<int>(capture.slot) + 1);
            Serial.print(" piece ");
            Serial.print(static_cast<int>(capture.piece) + 1);
            Serial.print(" orient ");
            Serial.print(static_cast<int>(capture.orient) + 1);
            Serial.print(" spread ");
            Serial.print(capture.spread);
            Serial.print(" mean ");
            Serial.println(capture.mean);
            break;
        }
    }
}

/* One line per journal record, in the byte order the store uses, so the block
 * can be read back by the import parser without guessing. The write-offs
 * follow the captures: kind 3 is not a capture, byte 5 carries the kind it
 * applies to */
void jig_print_campaign()
{
    Serial.println("\n/* --- BEGIN JIG CAMPAIGN v1 --- */");
    Serial.println("/* kind type piece orient slot extra  mean   ref  spread */");

    for (uint16_t index = 0; index < capture_count; ++index)
    {
        const JigCapture &capture = captures[index];
        Serial.print("{ ");
        Serial.print(static_cast<int>(capture.kind));
        Serial.print(", ");
        Serial.print(static_cast<int>(capture.type));
        Serial.print(", ");
        Serial.print(static_cast<int>(capture.piece));
        Serial.print(", ");
        Serial.print(static_cast<int>(capture.orient));
        Serial.print(", ");
        Serial.print(static_cast<int>(capture.slot));
        Serial.print(", 0, ");
        Serial.print(capture.mean);
        Serial.print(", ");
        Serial.print(capture.ref);
        Serial.print(", ");
        Serial.print(capture.spread);
        Serial.println(" },");
    }

    for (uint8_t index = 0; index < skip_count; ++index)
    {
        const JigSkip &skip = skips[index];
        Serial.print("{ ");
        Serial.print(static_cast<int>(JIG_STORE_KIND_SKIP));
        Serial.print(", ");
        Serial.print(static_cast<int>(skip.type));
        Serial.print(", ");
        Serial.print(static_cast<int>(skip.piece));
        Serial.print(", ");
        Serial.print(static_cast<int>(skip.orient));
        Serial.print(", ");
        Serial.print(static_cast<int>(skip.slot));
        Serial.print(", ");
        Serial.print(static_cast<int>(skip.kind));
        Serial.println(", 0, 0, 0 },");
    }

    Serial.println("/* --- END JIG CAMPAIGN --- */");
}

void jig_import_begin()
{
    import_active  = true;
    import_records = 0;
    import_errors  = 0;

    capture_count    = 0;
    skip_count       = 0;
    analysis_done    = false;
    campaign_printed = false;
    has_captured     = false;
    save_asked       = false;
    save_pending     = false;
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        ref_known[slot] = false;
        ref_value[slot] = 0;
    }
    jig_play_reset();
    tune_plateau_reset();

    Serial.println("   import: send the campaign block, END to finish");
}

bool jig_import_active()
{
    return import_active;
}

static void jig_import_reject(const char *line)
{
    if (import_errors < 8)
    {
        Serial.print("   rejected: ");
        Serial.println(line);
    }
    ++import_errors;
}

static void jig_import_finish()
{
    import_active = false;

    if (import_errors != 0)
    {
        /* A bad block must not replace the campaign already in flash: drop
         * what was parsed and reload the saved copy instead */
        capture_count = 0;
        skip_count    = 0;
        store_ready   = false;
        jig_store_load();
        save_asked   = true;
        save_pending = false;

        Serial.print("   import failed: ");
        Serial.print(import_errors);
        Serial.println(" lines rejected, the flash copy is unchanged");
        return;
    }

    jig_rebuild_refs();
    jig_store_save();
    save_asked   = true;
    save_pending = false;

    Serial.print("   import done: ");
    Serial.print(import_records);
    Serial.println(" records saved to flash");
}

void jig_import_line(const char *line)
{
    while (*line == ' ' || *line == '\t')
    {
        ++line;
    }
    if (*line == '\0')
    {
        return;
    }
    if (strncmp(line, "END", 3) == 0 || strstr(line, "END JIG CAMPAIGN") != nullptr)
    {
        jig_import_finish();
        return;
    }
    if (*line == '/' || *line == '#' || strncmp(line, "BEGIN", 5) == 0)
    {
        return;
    }

    /* Braces and commas become spaces so one sscanf reads the nine fields
     * however the block was pasted; a trailing comment after the values is
     * ignored because the last field stops on the slash */
    char clean[80] = {};
    uint8_t length = 0;
    for (const char *cursor = line; *cursor != '\0' && length + 1 < sizeof(clean); ++cursor)
    {
        const char value = (*cursor == '{' || *cursor == '}' || *cursor == ',') ? ' ' : *cursor;
        clean[length++]  = value;
    }

    int kind = 0, type = 0, piece = 0, orient = 0, slot = 0, extra = 0;
    int mean = 0, ref = 0, spread = 0;
    if (sscanf(clean, "%d %d %d %d %d %d %d %d %d", &kind, &type, &piece, &orient, &slot, &extra,
               &mean, &ref, &spread) != 9)
    {
        jig_import_reject(line);
        return;
    }

    /* A type index reaches TUNE_TYPE_HINTS in the analysis, so an imported
     * block must not be able to put an arbitrary byte there */
    const bool typeOk = (kind == 0) ? (type >= 0 && (type <= 3 || type == JIG_KEY_SLOT_IDLE)) :
                                      (type >= 0 && type < TUNE_TYPE_COUNT);

    if (kind < 0 || kind > 4 || slot < 0 || slot >= JIG_SLOT_COUNT || orient < 0 ||
        orient >= JIG_ORIENT_COUNT || piece < 0 || piece >= JIG_PIECES_PER_TYPE || !typeOk ||
        mean < 0 || mean > 32767 || ref < 0 || ref > 0xFFFF || spread < 0 || spread > 0xFFFF)
    {
        jig_import_reject(line);
        return;
    }

    if (kind == JIG_STORE_KIND_SKIP)
    {
        if (extra < 0 || extra > 4)
        {
            jig_import_reject(line);
            return;
        }
        jig_skip_add(static_cast<JigKind>(extra), static_cast<uint8_t>(type),
                     static_cast<uint8_t>(piece), static_cast<uint8_t>(orient),
                     static_cast<uint8_t>(slot));
    }
    else
    {
        jig_record(static_cast<JigKind>(kind), static_cast<uint8_t>(type),
                   static_cast<uint8_t>(piece), static_cast<uint8_t>(orient),
                   static_cast<uint8_t>(slot), static_cast<int16_t>(mean),
                   static_cast<uint16_t>(ref), static_cast<uint16_t>(spread));
    }
    ++import_records;
}

void jig_start_mode()
{
    if (test_mode != TestMode::Calibration)
    {
        Serial.println("jig mode works in calibration mode ('c' to switch)");
        return;
    }

    /* Whatever a reset left behind comes back before the plan is computed,
     * so the walk resumes on the pose it stopped at */
    jig_store_load();

    if (analysis_done)
    {
        jig_analyse();
        return;
    }

    jig_active     = true;
    target_printed = false;
    has_captured   = false;
    tune_plateau_reset();

    Serial.println("\n--- JIG MODE ---");
    if (capture_count > 0)
    {
        Serial.print("   resuming: ");
        Serial.print(capture_count);
        Serial.println(" captures in RAM");
    }
    Serial.println("   no keypress needed: place a piece and wait for the capture");
    jig_print_help();

    JigTarget target;
    if (!jig_next_target(target))
    {
        jig_analyse();
        jig_active = false;
    }
}

void jig_stop_mode()
{
    if (!jig_active)
    {
        return;
    }
    jig_active = false;
    jig_store_save();
    Serial.print("\n--- JIG MODE stopped, ");
    Serial.print(capture_count);
    Serial.println(" captures kept ---");
    jig_print_progress();
}

void jig_clear_captures()
{
    capture_count    = 0;
    skip_count       = 0;
    analysis_done    = false;
    campaign_printed = false;
    has_captured     = false;
    save_asked       = false;
    save_pending     = false;
    jig_play_reset();
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        ref_known[slot] = false;
        ref_value[slot] = 0;
    }
    jig_store_save();
    Serial.println("   jig captures cleared");
}

void jig_forget_slot(uint8_t slot)
{
    uint16_t kept = 0;

    /* Compact the store in place: the order only matters for the dump, and
     * the lookups take the newest match, so keeping the relative order of
     * what survives is enough */
    for (uint16_t index = 0; index < capture_count; ++index)
    {
        if (captures[index].slot != slot)
        {
            captures[kept++] = captures[index];
        }
    }

    Serial.print("   slot ");
    Serial.print(static_cast<int>(slot) + 1);
    Serial.print(": ");
    Serial.print(capture_count - kept);
    Serial.println(" captures forgotten, the plan will ask for them again");

    capture_count   = kept;
    ref_known[slot] = false;
    ref_value[slot] = 0;
    analysis_done   = false;
    has_captured    = false;
    save_asked      = false;
    save_pending    = false;
    jig_store_save();
}

/* ========================================== */
/* Gain check */
/* ========================================== */
/* Read-only check asked from the shell after a mechanical change: measure the
 * empty slot, then the gain reference piece, and print the ratio against the
 * reference slot. It never records, so a bad placement costs nothing */
enum class GainCheck : uint8_t
{
    Empty, /* waiting for the slot to settle empty */
    Piece  /* waiting for the reference piece */
};

static bool gain_check_active     = false;
static bool gain_check_hinted     = false;
static GainCheck gain_check_state = GainCheck::Empty;
static uint8_t gain_check_slot    = 0;
static uint8_t gain_check_piece   = 0;
static int32_t gain_check_base    = 0;
static uint16_t gain_check_idle   = 0;

void jig_gain_check(uint8_t slot)
{
    jig_store_load();

    uint8_t piece = 0;
    if (!jig_gain_piece(piece))
    {
        Serial.println("   gain check: no gain pass in the store");
        return;
    }

    const JigCapture *base = jig_find(JigKind::Gain, 0, piece, 0, JIG_REFERENCE_SLOT);
    if (base == nullptr)
    {
        Serial.println("   gain check: no reference gain capture");
        return;
    }

    gain_check_base = jig_deviation(base);
    if (gain_check_base == 0)
    {
        Serial.println("   gain check: reference gain is zero");
        return;
    }

    gain_check_active = true;
    gain_check_hinted = false;
    gain_check_state  = GainCheck::Empty;
    gain_check_slot   = slot;
    gain_check_piece  = piece;
    gain_check_idle   = 0;
    tune_plateau_reset();

    Serial.print("\n--- GAIN CHECK, slot ");
    Serial.print(static_cast<int>(slot) + 1);
    Serial.println(" ---");
    Serial.print("   leave it empty, holding still; reference is ");
    Serial.print(TUNE_TYPE_HINTS[0]);
    Serial.print(" piece ");
    Serial.println(static_cast<int>(piece) + 1);
}

bool jig_gain_check_active()
{
    return gain_check_active;
}

void jig_gain_check_cancel()
{
    gain_check_active = false;
    tune_plateau_reset();
}

void jig_gain_check_poll()
{
    if (!gain_check_active)
    {
        return;
    }

    int16_t mean = 0;
    if (!tune_read_slot(gain_check_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }

    if (gain_check_state == GainCheck::Empty)
    {
        const uint16_t expected = jig_ref_for(gain_check_slot);
        if (expected != 0 && tune_gap(mean, expected) > static_cast<int32_t>(JIG_IDLE_PLAUSIBLE))
        {
            tune_plateau_reset();
            if (!gain_check_hinted)
            {
                gain_check_hinted = true;
                Serial.print("   idle reads ");
                Serial.print(mean);
                Serial.print(", expected about ");
                Serial.print(expected);
                Serial.println(": remove the piece, or any other key to cancel");
            }
            return;
        }
        gain_check_hinted = false;

        tune_plateau_add(mean);
        if (!tune_plateau_stable())
        {
            return;
        }

        gain_check_idle  = static_cast<uint16_t>(tune_plateau_mean());
        gain_check_state = GainCheck::Piece;
        tune_plateau_reset();

        Serial.print("   idle ");
        Serial.print(gain_check_idle);
        Serial.print(": place ");
        Serial.print(TUNE_TYPE_HINTS[0]);
        Serial.print(" piece ");
        Serial.print(static_cast<int>(gain_check_piece) + 1);
        Serial.println(" (text readable), holding still");
        return;
    }

    if (tune_gap(mean, gain_check_idle) < static_cast<int32_t>(TUNE_PRESENT_DELTA))
    {
        tune_plateau_reset();
        return;
    }

    tune_plateau_add(mean);
    if (!tune_plateau_stable())
    {
        return;
    }

    const int16_t value     = tune_plateau_mean();
    const int32_t deviation = static_cast<int32_t>(value) - static_cast<int32_t>(gain_check_idle);
    const int32_t gain =
        static_cast<int32_t>((static_cast<int64_t>(deviation) * 1000) / gain_check_base);

    Serial.print("   gain ");
    Serial.print(gain / 1000);
    Serial.print('.');
    Serial.print((gain % 1000) / 10);
    Serial.print("  dev ");
    Serial.print(deviation);
    Serial.print("  base ");
    Serial.println(gain_check_base);

    gain_check_active = false;
    tune_plateau_reset();
}

/* ========================================== */
/* Play check */
/* ========================================== */
/* Read-only walk check, the play counterpart of the gain check: measure the
 * empty slot, then the reference piece in its marked pose, and print the
 * position fraction the analysis would use. It never records */
enum class PlayCheck : uint8_t
{
    Empty, /* waiting for the slot to settle empty */
    Arm,   /* waiting for the piece to settle before the window */
    Walk   /* window running */
};

static bool play_check_active      = false;
static bool play_check_hinted      = false;
static PlayCheck play_check_state  = PlayCheck::Empty;
static uint8_t play_check_slot     = 0;
static uint8_t play_check_piece    = 0;
static uint8_t play_check_orient   = 0;
static uint16_t play_check_idle    = 0;
static uint32_t play_check_start   = 0;
static int16_t play_check_min      = 0;
static int16_t play_check_max      = 0;
static int32_t play_check_sum      = 0;
static uint16_t play_check_samples = 0;

void jig_play_check(uint8_t slot)
{
    jig_store_load();

    uint8_t piece = 0;
    if (!jig_gain_piece(piece))
    {
        Serial.println("   play check: no gain pass in the store");
        return;
    }

    play_check_active  = true;
    play_check_hinted  = false;
    play_check_state   = PlayCheck::Empty;
    play_check_slot    = slot;
    play_check_piece   = piece;
    play_check_orient  = jig_best_orient(0, piece);
    play_check_idle    = 0;
    play_check_samples = 0;
    tune_plateau_reset();

    Serial.print("\n--- PLAY CHECK, slot ");
    Serial.print(static_cast<int>(slot) + 1);
    Serial.println(" ---");
    Serial.print("   reference: ");
    Serial.print(TUNE_TYPE_HINTS[0]);
    Serial.print(" piece ");
    Serial.print(static_cast<int>(piece) + 1);
    Serial.print(", pose ");
    Serial.print(jig_orientation_hint(play_check_orient));
    Serial.print(", ");
    Serial.println(jig_mark_edge_hint(play_check_orient));
    Serial.println("   leave it empty, holding still");
}

bool jig_play_check_active()
{
    return play_check_active;
}

void jig_play_check_cancel()
{
    play_check_active = false;
    tune_plateau_reset();
}

void jig_play_check_poll()
{
    if (!play_check_active)
    {
        return;
    }

    int16_t mean = 0;
    if (!tune_read_slot(play_check_slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }

    if (play_check_state == PlayCheck::Empty)
    {
        const uint16_t expected = jig_ref_for(play_check_slot);
        if (expected != 0 && tune_gap(mean, expected) > static_cast<int32_t>(JIG_IDLE_PLAUSIBLE))
        {
            tune_plateau_reset();
            if (!play_check_hinted)
            {
                play_check_hinted = true;
                Serial.print("   idle reads ");
                Serial.print(mean);
                Serial.print(", expected about ");
                Serial.print(expected);
                Serial.println(": remove the piece, or any key to cancel");
            }
            return;
        }
        play_check_hinted = false;

        tune_plateau_add(mean);
        if (!tune_plateau_stable())
        {
            return;
        }

        play_check_idle  = static_cast<uint16_t>(tune_plateau_mean());
        play_check_state = PlayCheck::Arm;
        tune_plateau_reset();

        Serial.print("   idle ");
        Serial.print(play_check_idle);
        Serial.println(": place the piece in that pose, hold it still to start");
        return;
    }

    if (play_check_state == PlayCheck::Arm)
    {
        if (tune_gap(mean, play_check_idle) < static_cast<int32_t>(TUNE_PRESENT_DELTA))
        {
            tune_plateau_reset();
            return;
        }

        tune_plateau_add(mean);
        if (!tune_plateau_stable())
        {
            return;
        }

        play_check_state   = PlayCheck::Walk;
        play_check_start   = millis();
        play_check_min     = mean;
        play_check_max     = mean;
        play_check_sum     = mean;
        play_check_samples = 1;
        tune_plateau_reset();

        Serial.print("   window open: walk it around the four corners for ");
        Serial.print(JIG_PLAY_WINDOW_MS / 1000);
        Serial.println(" s");
        return;
    }

    if (tune_gap(mean, play_check_idle) < static_cast<int32_t>(TUNE_PRESENT_DELTA))
    {
        play_check_state = PlayCheck::Arm;
        tune_plateau_reset();
        Serial.println("   piece left the slot: window restarts when it is back");
        return;
    }

    play_check_min = mean < play_check_min ? mean : play_check_min;
    play_check_max = mean > play_check_max ? mean : play_check_max;
    play_check_sum += mean;
    ++play_check_samples;

    if ((millis() - play_check_start) < JIG_PLAY_WINDOW_MS)
    {
        return;
    }

    const int16_t value   = static_cast<int16_t>(play_check_sum / play_check_samples);
    const uint16_t spread = static_cast<uint16_t>(play_check_max - play_check_min);
    const int32_t deviate = tune_gap(value, play_check_idle);
    int32_t fraction = deviate == 0 ?
                           JIG_PLAY_PERMILLE :
                           static_cast<int32_t>((static_cast<int64_t>(spread) * 500) / deviate);
    if (fraction < JIG_PLAY_PERMILLE)
    {
        fraction = JIG_PLAY_PERMILLE;
    }

    Serial.print("   play ");
    Serial.print(fraction / 10);
    Serial.print('.');
    Serial.print(fraction % 10);
    Serial.print("%  spread ");
    Serial.print(spread);
    Serial.print("  mean ");
    Serial.print(value);
    Serial.print("  idle ");
    Serial.println(play_check_idle);

    play_check_active = false;
    tune_plateau_reset();
}

/* ========================================== */
/* Tune mode */
/* ========================================== */
/* Empirical per-slot calibration: walk the real pieces in the slot, centre
 * and corners, and take the row from the measured ranges instead of the
 * census + gain + play model. Everything stays in RAM: the block printed at
 * stop is what gets pasted into piece_thresholds.h */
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
            led_strip_fill(200, 0, 0);
            led_strip_show();
            delay(150);
            led_strip_fill(0, 0, 0);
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

    /* Calibration rests with the 5V LED rail off, and an APA106 ignores every
     * frame while unpowered: raise it once for the session, after the settle
     * time the strip needs, and drop it again when the mode goes dark */
    if (state == TuneLed::Off)
    {
        led_strip_fill(0, 0, 0);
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
        led_strip_fill(128, 64, 0);
        break;
    case TuneLed::Measuring:
        led_strip_fill(0, 128, 0);
        break;
    case TuneLed::Move:
        led_strip_fill(0, 160, 0);
        break;
    case TuneLed::Left:
        led_strip_fill(128, 0, 0);
        break;
    case TuneLed::Off:
    default:
        led_strip_fill(0, 0, 0);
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
        led_strip_fill(0, 160, 0);
        led_strip_show();
        delay(100);
        led_strip_fill(0, 0, 0);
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
        return;
    }

    const uint16_t row[GASPETTO_ADC_COLS] = {
        TUNE_FORWARD_FLOOR,
        tune_round5((maxF + minTR) / 2),
        tune_round5((maxTR + static_cast<int32_t>(tune_empty_min)) / 2),
        tune_round5((static_cast<int32_t>(tune_empty_max) + minLC) / 2),
        tune_round5((maxLC + minTL) / 2),
        0xFFFFU,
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
}

bool tune_is_active()
{
    return tune_active;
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
}

/* Writing off the pose on screen: a piece that is broken or lost takes all
 * four of its orientations at once, a single pose only itself */
static void jig_skip_shown()
{
    if (!target_printed)
    {
        Serial.println("   no pose on screen to write off");
        return;
    }

    if (shown_target.kind == JigKind::Census)
    {
        for (uint8_t orient = 0; orient < JIG_ORIENT_COUNT; ++orient)
        {
            jig_skip_add(JigKind::Census, shown_target.type, shown_target.piece, orient,
                         shown_target.slot);
        }
        Serial.print("   piece ");
        Serial.print(static_cast<int>(shown_target.piece) + 1);
        Serial.print(" written off: ");
        Serial.println(TUNE_TYPE_HINTS[shown_target.type]);
    }
    else
    {
        jig_skip_add(shown_target.kind, shown_target.type, shown_target.piece, shown_target.orient,
                     shown_target.slot);
        Serial.println("   pose written off");
    }

    target_printed = false;
    tune_plateau_reset();
}

/* The idle level of a slot is the last one recorded for it, so any change to
 * the store has to rebuild them: after an undo or a restart, the stale value
 * would be the one from the dropped capture */
static void jig_rebuild_refs()
{
    for (uint8_t slot = 0; slot < JIG_SLOT_COUNT; ++slot)
    {
        ref_known[slot] = false;
        ref_value[slot] = 0;
    }

    for (uint16_t index = 0; index < capture_count; ++index)
    {
        const JigCapture &capture = captures[index];
        if (capture.kind == JigKind::Idle)
        {
            ref_known[capture.slot] = true;
            ref_value[capture.slot] = static_cast<uint16_t>(capture.mean);
        }
    }
}

/* Redoing a piece: its poses are dropped and the walk starts it again at
 * orientation 1. Everything else is kept, so a piece placed badly costs four
 * poses, not the whole census. It targets the piece just measured rather than
 * the one on screen: by the time a mistake is noticed the prompt has already
 * moved to the next piece, and that is the piece nobody wants to redo */
static void jig_restart_piece(uint8_t type, uint8_t piece)
{
    uint16_t kept = 0;
    for (uint16_t index = 0; index < capture_count; ++index)
    {
        const JigCapture &capture = captures[index];
        if (capture.kind == JigKind::Census && capture.type == type && capture.piece == piece)
        {
            continue;
        }
        captures[kept++] = capture;
    }
    const uint16_t dropped = capture_count - kept;
    capture_count          = kept;

    /* A write-off goes with it, otherwise the piece would never come back */
    uint8_t keptSkips = 0;
    for (uint8_t index = 0; index < skip_count; ++index)
    {
        const JigSkip &skip = skips[index];
        if (skip.kind == JigKind::Census && skip.type == type && skip.piece == piece)
        {
            continue;
        }
        skips[keptSkips++] = skip;
    }
    skip_count = keptSkips;

    jig_rebuild_refs();

    Serial.print("   ");
    Serial.print(TUNE_TYPE_HINTS[type]);
    Serial.print(" piece ");
    Serial.print(static_cast<int>(piece) + 1);
    Serial.print(" restarted, ");
    Serial.print(dropped);
    Serial.println(" poses dropped");

    analysis_done     = false;
    has_captured      = false;
    target_printed    = false;
    last_census_valid = false;
    save_asked        = false;
    save_pending      = false;
    jig_store_save();
    tune_plateau_reset();
}

/* Stepping back one capture: the pose comes back on screen and the operator
 * can place it again. Finer than restarting a whole piece when only the last
 * orientation was captured badly */
static void jig_undo_last()
{
    if (capture_count == 0)
    {
        Serial.println("   nothing recorded yet");
        return;
    }

    const JigCapture last = captures[--capture_count];

    Serial.print("   undone: ");
    switch (last.kind)
    {
    case JigKind::Idle:
        Serial.print("idle of slot ");
        Serial.println(static_cast<int>(last.slot) + 1);
        break;
    case JigKind::Census:
        Serial.print(TUNE_TYPE_HINTS[last.type]);
        Serial.print(" piece ");
        Serial.print(static_cast<int>(last.piece) + 1);
        Serial.print(" orient ");
        Serial.println(static_cast<int>(last.orient) + 1);
        break;
    case JigKind::Gain:
        Serial.print("gain of slot ");
        Serial.print(static_cast<int>(last.slot) + 1);
        Serial.print(", piece ");
        Serial.println(static_cast<int>(last.piece) + 1);
        break;
    case JigKind::Play:
        Serial.print("play of slot ");
        Serial.print(static_cast<int>(last.slot) + 1);
        Serial.print(", piece ");
        Serial.println(static_cast<int>(last.piece) + 1);
        break;
    }

    if (last.kind == JigKind::Census)
    {
        last_census_valid = false;
    }
    jig_rebuild_refs();

    analysis_done  = false;
    has_captured   = false;
    target_printed = false;
    save_asked     = false;
    save_pending   = false;
    jig_store_save();
    tune_plateau_reset();
}

void jig_run_key(char key)
{
    /* The save question owns the keys until it is answered: 'n' must not be
     * read as the restart-piece command here */
    if (save_pending)
    {
        if (key == 'y' || key == 'Y')
        {
            save_pending = false;
            jig_store_save();
            Serial.println("   campaign saved to flash");
        }
        else if (key == 'n' || key == 'N')
        {
            save_pending = false;
            Serial.println("   tail kept in RAM only; the flash keeps the last auto-save");
        }
        else
        {
            Serial.println("   answer y or n");
        }
        return;
    }

    switch (key)
    {
    case ' ':
        capture_now = true;
        Serial.println("   [capture on the next settled reading]");
        break;
    case 'd':
        jig_dump_captures();
        break;
    case 'e':
        jig_print_campaign();
        break;
    case 'n':
        if (last_census_valid)
        {
            jig_restart_piece(last_census_type, last_census_piece);
        }
        else if (target_printed && shown_target.kind == JigKind::Census)
        {
            jig_restart_piece(shown_target.type, shown_target.piece);
        }
        else
        {
            Serial.println("   no census piece to restart yet");
        }
        break;
    case 'b':
        jig_undo_last();
        break;
    case 'N':
        jig_skip_shown();
        break;
    case 'j':
    case 'q':
    case 'x':
        jig_stop_mode();
        break;
    case 'X':
        jig_clear_captures();
        jig_stop_mode();
        break;
    case 'k':
        Serial.println("   stop first ('q'), then type the slot number and k, e.g. 19k");
        break;
    case '?':
        jig_print_help();
        break;
    default:
        break;
    }
}

/* The last records may not have reached the flash yet: ask once, then run the
 * analysis on the RAM copy whatever the answer */
static void jig_print_save_prompt()
{
    Serial.println();
    Serial.print("   campaign complete: ");
    Serial.print(capture_count);
    Serial.println(" captures in RAM.");
    Serial.println("   save them to flash? y = write, n = keep the last auto-save");
}

void jig_poll()
{
    JigTarget target;
    if (!jig_next_target(target))
    {
        if (!analysis_done)
        {
            if (!save_asked)
            {
                save_asked   = true;
                save_pending = true;
                jig_print_save_prompt();
            }
            if (save_pending)
            {
                return;
            }
            jig_analyse();
        }
        jig_active = false;
        return;
    }

    /* The prompt follows the target: printed once, then left alone while the
     * operator handles the piece */
    if (!target_printed || target.kind != shown_target.kind || target.type != shown_target.type ||
        target.piece != shown_target.piece || target.orient != shown_target.orient ||
        target.slot != shown_target.slot)
    {
        /* A capture taken in another slot says nothing about the plateau in
         * this one, so the comparison value is dropped on a slot change;
         * inside a slot it survives, which is what keeps a placement that has
         * not moved from being recorded twice */
        if (!has_captured || captured_slot != target.slot)
        {
            has_captured = false;
        }
        jig_print_target(target);
        shown_target    = target;
        target_printed  = true;
        idle_rejects    = 0;
        unchanged_polls = 0;
        tune_plateau_reset();
        jig_play_reset();
    }

    int16_t mean = 0;
    if (!tune_read_slot(target.slot, mean))
    {
        Serial.println("   read FAIL, retrying");
        return;
    }

    if (target.kind == JigKind::Play)
    {
        const uint16_t ref = jig_ref_for(target.slot);
        if (ref == 0)
        {
            Serial.println("   no idle reference for this slot, redo it with k<slot>");
            return;
        }

        const bool present = tune_gap(mean, ref) >= static_cast<int32_t>(TUNE_PRESENT_DELTA);

        if (!play_active)
        {
            /* The window starts from a settled reading, not from the piece
             * still being put down: after the gain the operator has to turn
             * it to its marked pose, and that rotation must not land in the
             * spread */
            if (!present)
            {
                tune_plateau_reset();
                return;
            }
            tune_plateau_add(mean);
            if (!tune_plateau_stable())
            {
                return;
            }
            play_active      = true;
            play_left_hinted = false;
            play_start_ms    = millis();
            play_min         = mean;
            play_max         = mean;
            play_sum         = mean;
            play_samples     = 1;
            play_slot        = target.slot;
            tune_plateau_reset();
            Serial.print("   window open: walk it around the four corners for ");
            Serial.print(JIG_PLAY_WINDOW_MS / 1000);
            Serial.println(" s");
            return;
        }

        if (play_slot != target.slot)
        {
            jig_play_reset();
            return;
        }

        if (!present)
        {
            if (!play_left_hinted)
            {
                play_left_hinted = true;
                Serial.println("   piece left the slot: the window restarts when it is back");
            }
            jig_play_reset();
            return;
        }

        play_min = mean < play_min ? mean : play_min;
        play_max = mean > play_max ? mean : play_max;
        play_sum += mean;
        ++play_samples;

        if ((millis() - play_start_ms) < JIG_PLAY_WINDOW_MS)
        {
            return;
        }

        const int16_t value   = static_cast<int16_t>(play_sum / play_samples);
        const uint16_t spread = static_cast<uint16_t>(play_max - play_min);

        jig_record(JigKind::Play, target.type, target.piece, target.orient, target.slot, value, ref,
                   spread);

        Serial.print("   play mean ");
        Serial.print(value);
        Serial.print(" spread ");
        Serial.print(spread);
        Serial.print(" over ");
        Serial.print(play_samples);
        Serial.println(" samples");

        has_captured    = true;
        captured_value  = value;
        captured_slot   = target.slot;
        unchanged_polls = 0;
        capture_now     = false;
        target_printed  = false;
        jig_play_reset();
        tune_plateau_reset();
        return;
    }

    if (target.kind == JigKind::Idle)
    {
        /* An idle level becomes the reference every deviation in that slot is
         * taken against, so a piece still sitting there would poison the
         * whole slot. The reading has to land where an idle can: near the
         * level this slot last showed, or near the reference slot's own */
        const uint16_t expected = ref_known[target.slot] ? ref_value[target.slot] :
                                                           jig_ref_for(JIG_REFERENCE_SLOT);
        if (!capture_now && expected != 0 &&
            tune_gap(mean, expected) > static_cast<int32_t>(JIG_IDLE_PLAUSIBLE))
        {
            tune_plateau_reset();
            /* Silence would look like a hang: say what is refused and how to
             * override it, once every few seconds */
            if (idle_rejects < 0xFF)
            {
                ++idle_rejects;
            }
            if (idle_rejects == JIG_IDLE_REJECT_HINT)
            {
                Serial.print("   idle reads ");
                Serial.print(mean);
                Serial.print(", expected about ");
                Serial.print(expected);
                Serial.println(": remove the piece, or SPACE to force it");
            }
            return; /* probably a piece still in the slot: wait for it to go */
        }
        idle_rejects = 0;

        /* An idle level is the reference every other capture is taken
         * against, so it is recorded from a settled plateau and never from a
         * single reading - SPACE only lifts the plausibility guard, it does
         * not let a moving reading through */
        tune_plateau_add(mean);
        if (!tune_plateau_stable())
        {
            return;
        }

        const int16_t value = tune_plateau_mean();
        jig_record(JigKind::Idle, target.type, 0, 0, target.slot, value,
                   static_cast<uint16_t>(value), 0);
        Serial.print("   idle measured: ");
        Serial.println(value);

        has_captured    = true;
        captured_value  = value;
        captured_slot   = target.slot;
        unchanged_polls = 0;
        capture_now     = false;
        target_printed  = false;
        tune_plateau_reset();
        return;
    }

    const uint16_t ref = jig_ref_for(target.slot);
    if (ref == 0)
    {
        Serial.println("   no idle reference for this slot, redo it with k<slot>");
        return;
    }

    if (!capture_now)
    {
        /* A piece has to be present... */
        if (tune_gap(mean, ref) < static_cast<int32_t>(TUNE_PRESENT_DELTA))
        {
            tune_plateau_reset();
            return;
        }
        /* ...and the reading has to have moved since the last capture, since
         * a plateau that has not changed is the one already recorded. A
         * centred magnet never moves, so after a few refusals the capture is
         * taken anyway and the prompt says the value did not change */
        if (has_captured && captured_slot == target.slot &&
            tune_gap(mean, captured_value) < static_cast<int32_t>(JIG_REARM_DELTA))
        {
            if (unchanged_polls < 0xFF)
            {
                ++unchanged_polls;
            }
            if (unchanged_polls < JIG_STUCK_POLLS)
            {
                tune_plateau_reset();
                return;
            }
            if (unchanged_polls == JIG_STUCK_POLLS)
            {
                Serial.print("   reading did not move by ");
                Serial.print(JIG_REARM_DELTA);
                Serial.println(" counts: recording it as it stands");
            }
        }
        else
        {
            unchanged_polls = 0;
        }
    }

    tune_plateau_add(mean);
    if (!tune_plateau_stable())
    {
        return;
    }

    const int16_t value    = tune_plateau_mean();
    const int32_t captured = static_cast<int32_t>(value) - static_cast<int32_t>(ref);

    jig_record(target.kind, target.type, target.piece, target.orient, target.slot, value, ref, 0);

    Serial.print("   captured ");
    Serial.print(target.kind == JigKind::Census ? "census" : "gain");
    Serial.print(" dev ");
    if (captured >= 0)
    {
        Serial.print('+');
    }
    Serial.println(captured);

    has_captured    = true;
    captured_value  = value;
    captured_slot   = target.slot;
    unchanged_polls = 0;
    capture_now     = false;
    target_printed  = false;
    tune_plateau_reset();

    if (target.kind == JigKind::Census)
    {
        last_census_valid = true;
        last_census_type  = target.type;
        last_census_piece = target.piece;
    }
}
