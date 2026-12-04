/* USB key shell: context prompt, help text, character echo and the command
 * dispatcher */
#include "FirmwareVersion.h"
#include "WireVersion.h"
#include "dfu_bootloader.h"
#include "hwtest.h"

#ifdef TEST_ADS1115

/* The key list, shown on demand by '?'. Short and grouped: the boot only
 * prints a hint and the prompt, so the console stays readable */
void shell_print_usb_help()
{
    /* Only the keys that mean something here: a health-mode list that offers
     * the slot monitors is what made the old shell feel ambiguous */
    if (test_mode == TestMode::Health)
    {
        Serial.println("   health mode");
        Serial.println("   h rerun cycle | c calibration | s health cycle");
        Serial.println("   e stream | r ping | l leds | t radio | v version");
        Serial.println("   b deep sleep | d/D DFU bootloader | R reset | ? help");
    }
    else
    {
        Serial.println("   calibration mode");
        Serial.println("   c scan | s scan | h health");
        Serial.println("   m live monitor | f frozen | T tune | V validate");
        Serial.println("   i summary | F forget | j jump | p send | e stream | r ping");
        Serial.println("   l leds | t radio");
        Serial.println("   v version | b deep sleep | d/D DFU bootloader | R reset | ? help");
    }
}

/* The prompt says which context consumes the next key, so a key that changes
 * meaning inside a menu is never a surprise */
void shell_print_prompt()
{
    const char *mode = (test_mode == TestMode::Health) ? "health" : "calibration";

    if (led_menu_active)
    {
        Serial.print(mode);
        Serial.print("/leds> ");
    }
    else if (radio_menu_active)
    {
        Serial.print(mode);
        Serial.print("/radio> ");
    }
    else
    {
        Serial.print(mode);
        Serial.print("> ");
    }
}

/* Sliced delay so USB commands keep being polled while a test cycle waits.
 * Rail settle delays keep the plain delay(): the electrical settling must
 * not be interrupted */
void shell_delay_with_usb(uint32_t totalMs)
{
    constexpr uint32_t SLICE_MS = 50;
    uint32_t remaining          = totalMs;
    while (remaining > 0)
    {
        const uint32_t slice = remaining > SLICE_MS ? SLICE_MS : remaining;
        delay(slice);
        remaining -= slice;
        radio_discard_incoming();
        shell_handle_usb_commands();
    }
}

/* Identity of the firmware in flash: the shell runs on the board, so this is
 * the build that is really there, not the one in the editor */
static void shell_print_version()
{
    Serial.print("   hw-test build ");
    Serial.print(FW_VERSION);
    Serial.print(" (");
    Serial.print(FW_BUILD);
    Serial.print("), wire protocol v");
    Serial.println(static_cast<int>(kWireProtocolVersion));
}

/* Ask for a slot on its own line. One rule instead of a digit prefix: the
 * command key comes first and the number follows, so there is no syntax to
 * remember and no stale digits to clear */
uint8_t shell_ask_slot(const char *action)
{
    constexpr uint32_t ENTRY_TIMEOUT_MS = 10000;

    uint16_t value         = 0;
    bool any               = false;
    const uint32_t started = millis();

    Serial.print("   ");
    Serial.print(action);
    Serial.print(": slot 1-");
    Serial.print(static_cast<int>(CALIBRATION_SLOT_COUNT));
    Serial.print(" (0 cancels) ? ");

    while (millis() - started < ENTRY_TIMEOUT_MS)
    {
        if (Serial.available() <= 0)
        {
            delay(1);
            continue;
        }

        const int incoming = Serial.read();

        if (incoming == '\r' || incoming == '\n')
        {
            if (any)
            {
                Serial.println();
                break;
            }
            /* The line ending that came with the command: nothing typed yet */
            continue;
        }
        if (incoming >= '0' && incoming <= '9')
        {
            value = static_cast<uint16_t>(value * 10 + (incoming - '0'));
            any   = true;
            Serial.print(static_cast<char>(incoming));
            continue;
        }

        /* Any other byte ends the entry once a digit is in: terminals send
         * Enter as CR, LF, both, or an escape sequence, and the operator
         * means to submit either way. Without digits it is a real key, so the
         * prompt cancels and says so */
        if (any)
        {
            Serial.println();
            break;
        }

        Serial.println(" [cancelled]");
        return 0;
    }

    if (!any || value < 1 || value > CALIBRATION_SLOT_COUNT)
    {
        Serial.println("   no slot given");
        return 0;
    }

    return static_cast<uint8_t>(value);
}

/* Yes/no answer for the session prompts: only a visible key decides, so a
 * stray newline from the command that opened the prompt cannot resume a
 * session by accident */
bool shell_ask_yes_no(const char *question)
{
    constexpr uint32_t ENTRY_TIMEOUT_MS = 10000;

    const uint32_t started = millis();
    Serial.print("   ");
    Serial.print(question);
    Serial.print(" (y/n) ? ");

    while (millis() - started < ENTRY_TIMEOUT_MS)
    {
        if (Serial.available() <= 0)
        {
            delay(1);
            continue;
        }

        const int incoming = Serial.read();
        if (incoming == 'y' || incoming == 'Y')
        {
            Serial.println("y");
            return true;
        }
        if (incoming == 'n' || incoming == 'N')
        {
            Serial.println("n");
            return false;
        }
        if (incoming == '\r' || incoming == '\n' || incoming == ' ')
        {
            continue;
        }
    }

    Serial.println(" no answer");
    return false;
}

/* Mode switch for the h/c keys: both rails down, the calibration stats
 * cleared on entry, and the sensor rail handed back to the per-read lease */
void shell_enter_mode(TestMode mode)
{
    if (test_mode == mode)
    {
        /* Run it now, not through the loop: the prompt is printed when this
         * returns, so a deferred run would print its output after the prompt */
        Serial.println("   test already active, running it");
        if (mode == TestMode::Calibration)
        {
            scan_run_piece_calibration();
        }
        else
        {
            health_run_cycle();
        }
        return;
    }

    test_mode = mode;
    digitalWrite(PIN_MOSFET_3V3_SENSORS, HIGH);
    digitalWrite(PIN_MOSFET_5V_LEDS, HIGH);
    if (test_mode == TestMode::Calibration)
    {
        ads_reset_calibration_stats();
        /* The sensor rail goes up per reading now, so entering the mode only
         * takes it down: holding it up for the whole session is what warmed
         * the board and shifted every reading by ~370 counts */
        calibration_rails_on = false;
        Serial.println("   mode: calibration ('s' scan, 'm' monitor)");
    }
    else
    {
        calibration_rails_on = false;
        Serial.println("   mode: health");
    }
}

/* Terminal-style echo of typed keys: serial monitors do not echo locally,
 * so without this the operator types blind. Printable characters print as
 * they arrive and build the line under the fingers; SPACE is a command key
 * with no visible glyph so it marks itself; CR is dropped because LF is the
 * line end (the same convention the import parser follows) */
static void shell_echo_typed_key(int incoming)
{
    if (incoming == '\n')
    {
        Serial.println();
        return;
    }
    if (incoming == ' ')
    {
        Serial.print("[SP]");
        return;
    }
    if (incoming >= '!' && incoming <= '~')
    {
        Serial.print(static_cast<char>(incoming));
    }
}

void shell_handle_usb_commands()
{
    while (Serial.available() > 0)
    {
        const int incoming = Serial.read();

        shell_echo_typed_key(incoming);

        /* The validation walk runs from the polling loop and owns the keys
         * while it runs: q pauses the session, the other keys fix a piece */
        if (validate_is_active())
        {
            if (incoming != '\n' && incoming != '\r')
            {
                Serial.println();
                validate_key(static_cast<char>(incoming));
            }
            continue;
        }

        /* The tune mode runs from the polling loop; any key stops it, so a
         * sensor that shifted the idle more than the guard allows cannot
         * trap the operator in "remove the piece" forever */
        if (tune_is_active())
        {
            if (incoming != '\n' && incoming != '\r')
            {
                Serial.println();
                tune_key(static_cast<char>(incoming));
            }
            continue;
        }

        /* While a monitor runs, any key is a stop request, except 'p' inside
         * the car stream: there it sends the scanned program and the monitor
         * keeps running. The slot monitors leave 'p' alone */
        if (monitor_active)
        {
            if (car_stream_active && incoming == 'p')
            {
                car_stream_send_requested = true;
                continue;
            }

            if (incoming != '\n' && incoming != '\r')
            {
                Serial.println();
            }
            monitor_exit = true;
            /* Drop the rest of the burst: this stop key cuts a command typed
             * while the monitor ran, and the surviving tail would decode as a
             * different command. The operator retypes it once the monitor has
             * unwound, and the count makes the eaten characters visible */
            int dropped = 0;
            while (Serial.available() > 0)
            {
                Serial.read();
                ++dropped;
            }
            if (dropped > 0)
            {
                Serial.print(" [dropped ");
                Serial.print(dropped);
                Serial.println("]");
            }
            break;
        }

        /* Frozen slot monitor: SPACE arms one measurement window (swallowed
         * while a window already runs: one key, one measure), trailing
         * newlines are harmless, any other key quits with the same burst
         * drain as the live monitor */
        if (freeze_active)
        {
            if (incoming == ' ')
            {
                if (!freeze_measuring)
                {
                    freeze_measure = true;
                }
            }
            else if (incoming != '\r' && incoming != '\n')
            {
                Serial.println();
                freeze_exit = true;
                int dropped = 0;
                while (Serial.available() > 0)
                {
                    Serial.read();
                    ++dropped;
                }
                if (dropped > 0)
                {
                    Serial.print(" [dropped ");
                    Serial.print(dropped);
                    Serial.println("]");
                }
            }
            if (freeze_exit)
            {
                break;
            }
            continue;
        }

        if (led_menu_active)
        {
            if (incoming != '\n' && incoming != '\r')
            {
                Serial.println();
                leds_run_test_key(static_cast<char>(incoming));
            }
            shell_print_prompt();
            continue;
        }

        if (radio_menu_active)
        {
            if (incoming != '\n' && incoming != '\r')
            {
                Serial.println();
                radio_run_menu_key(static_cast<char>(incoming));
            }
            shell_print_prompt();
            continue;
        }

        /* Dangerous actions are uppercase so they never collide with a
         * single-key command. Lowercase 'r' pings the car: with the old
         * word matcher it was swallowed as the first letter of "reset" */
        if (incoming != '\n' && incoming != '\r')
        {
            Serial.println();
        }

        switch (incoming)
        {
        case 'h':
            shell_enter_mode(TestMode::Health);
            break;
        case 'c':
            shell_enter_mode(TestMode::Calibration);
            break;
        case 's':
            if (test_mode == TestMode::Calibration)
            {
                scan_run_piece_calibration();
            }
            else
            {
                health_run_cycle();
            }
            break;
        case '?':
            shell_print_usb_help();
            break;
        case 'v':
            shell_print_version();
            break;
        case 'l':
            leds_start_test_menu();
            break;
        case 't':
            radio_start_menu();
            break;
        case 'b':
            power_run_deep_sleep_test();
            break;
        case 'p':
            radio_run_send_pieces_test();
            break;
        case 'r':
            radio_run_ping();
            break;
        case 'e':
            radio_run_car_stream_test();
            break;
        case 'm': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   slot monitors work in calibration mode ('c')");
                break;
            }
            const uint8_t slot = shell_ask_slot("live monitor");
            if (slot != 0)
            {
                scan_run_slot_monitor(static_cast<uint8_t>(slot - 1));
            }
            break;
        }
        case 'f': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   slot monitors work in calibration mode ('c')");
                break;
            }
            const uint8_t slot = shell_ask_slot("frozen monitor");
            if (slot != 0)
            {
                scan_run_frozen_slot_monitor(static_cast<uint8_t>(slot - 1));
            }
            break;
        }
        /* Empirical fine tuning: walk the real pieces and generate the row.
         * A walk interrupted by a reset is offered back from the flash copy */
        case 'T': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   the tune mode works in calibration mode ('c')");
                break;
            }
            if (tune_session_paused())
            {
                Serial.print("   paused at ");
                tune_print_resume_point();
                Serial.println();
                if (shell_ask_yes_no("resume this tune"))
                {
                    tune_resume();
                    break;
                }
            }
            const uint8_t slot = shell_ask_slot("tune");
            if (slot != 0)
            {
                tune_begin(static_cast<uint8_t>(slot - 1));
            }
            break;
        }
        /* Read-only summary of the flash record: nothing is resumed and no
         * piece is measured, so the stored state can be inspected without a
         * decision. This is the key to use after a reset, before V */
        case 'i': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   the validation summary works in calibration mode ('c')");
                break;
            }
            validate_print_stored_report();
            break;
        }
        /* Forget stored validation: one slot or the whole campaign. The same
         * prompt also works from inside a session, on the F key */
        case 'F': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   the validation summary works in calibration mode ('c')");
                break;
            }
            validate_forget_prompt();
            break;
        }
        /* Continue the campaign at another slot without dropping the slots
         * already validated. From the shell it also restarts a paused one */
        case 'j': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   the validation jump works in calibration mode ('c')");
                break;
            }
            validate_jump_prompt();
            break;
        }
        /* Validation walk: check every piece family against the compiled
         * rows, with a pause that keeps the session in RAM. V after a pause
         * offers the exact spot back instead of asking the slot again */
        case 'V': {
            if (test_mode != TestMode::Calibration)
            {
                Serial.println("   the validate mode works in calibration mode ('c')");
                break;
            }
            if (validate_session_paused())
            {
                Serial.print("   paused at ");
                validate_print_resume_point();
                Serial.println();
                if (shell_ask_yes_no("resume this session"))
                {
                    validate_resume();
                    break;
                }
                Serial.println(
                    "   starting at another slot keeps the finished ones; F forgets them");
            }
            const uint8_t slot = shell_ask_slot("validate");
            if (slot != 0)
            {
                validate_begin(static_cast<uint8_t>(slot - 1));
            }
            break;
        }
        /* Lowercase alias for the PC link tool: it writes the production
         * shell's "dfu" line, and the first byte has to mean the same here.
         * The standalone bench keeps D as its documented key */
        case 'd':
        case 'D':
            Serial.println("   DFU: reflash or power-cycle to exit");
            enterDfuBootloader();
            break;
        case 'R':
            Serial.println("   MCU RESET");
            delay(50); /* let the line flush before the USB link drops */
            NVIC_SystemReset();
            break;
        default:
            break;
        }

        shell_print_prompt();
    }
}
#endif /* TEST_ADS1115 */
