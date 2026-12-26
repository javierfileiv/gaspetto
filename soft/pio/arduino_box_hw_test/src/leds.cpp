/* APA106 status LEDs: the setters, canned animations and the interactive
 * test menu, on top of the shared FastLED APA106 strip */
#include "hwtest.h"
#include "led_strip.h"

static_assert(LED_STRIP_COUNT == LED_STRIP_COUNT, "bench chain length must match the shared strip");

/* Prepare the data pin and send one dark frame. Call it AFTER the 5V
 * rail is up and settled: the APA106 ignores every frame sent while
 * unpowered */
void leds_begin()
{
    led_strip_begin();
}

constexpr uint8_t LED_STATE = 0;
constexpr uint8_t LED_RADIO = 1;
constexpr uint8_t LED_BUILD = 2;

/* Animation pacing: one constant per gesture class so the speed is tuned
 * in one place */
constexpr uint16_t SCAN_STEP_MS      = 300;  /* one pixel move in the scan bounce */
constexpr uint16_t CASCADE_STEP_MS   = 400;  /* one pixel step of the green cascade */
constexpr uint16_t FAST_BLINK_ON_MS  = 250;  /* lit half of the error blinks */
constexpr uint16_t FAST_BLINK_OFF_MS = 150;  /* dark half of the error blinks */
constexpr uint16_t SLOW_BLINK_ON_MS  = 500;  /* lit half of the amber blinks */
constexpr uint16_t SLOW_BLINK_OFF_MS = 250;  /* dark half of the amber blinks */
constexpr uint16_t HOLD_MS           = 2500; /* final state held before blackout */
constexpr uint16_t CHANNEL_HOLD_MS   = 2500; /* pure channel check, per color */
constexpr uint16_t WALK_STEP_MS      = 800;  /* one lit pixel in the walk */

bool led_menu_active = false;

/* Announces one intended pixel write; an index past the chain length is
 * logged as skipped so an incomplete board still shows the full walk */
static void leds_log_pixel(uint8_t led, LedColor color)
{
    Serial.print("[led] LED");
    Serial.print(led);
    if (led >= LED_STRIP_COUNT)
    {
        Serial.println(" skipped (out of range)");
        return;
    }
    Serial.print(" = rgb(");
    Serial.print(color.r);
    Serial.print(',');
    Serial.print(color.g);
    Serial.print(',');
    Serial.print(color.b);
    Serial.println(')');
}

void leds_blackout()
{
    Serial.println("[led] blackout");
    led_strip_fill(LedColors::OFF);
    led_strip_show();
}

void leds_set_one(uint8_t led, LedColor color)
{
    leds_log_pixel(led, color);
    led_strip_fill(LedColors::OFF);
    led_strip_set(led, color);
    led_strip_show();
}

void leds_set_two(uint8_t ledA, LedColor colorA, uint8_t ledB, LedColor colorB)
{
    leds_log_pixel(ledA, colorA);
    leds_log_pixel(ledB, colorB);
    led_strip_fill(LedColors::OFF);
    led_strip_set(ledA, colorA);
    led_strip_set(ledB, colorB);
    led_strip_show();
}

/* One white pixel at a time: the position check after a fresh solder
 * joint. The first dark index names the broken link, and every pixel
 * behind it stays dark too because the chain stops forwarding there */
void leds_run_walk_test()
{
    Serial.println("[led] walk test: one white pixel at a time");
    for (uint16_t i = 0; i < LED_STRIP_COUNT; ++i)
    {
        Serial.print("[led] walk: pixel ");
        Serial.print(i);
        Serial.println(" alone (white)");
        led_strip_fill(LedColors::OFF);
        led_strip_set(i, LedColors::WHITE);
        led_strip_show();
        delay(WALK_STEP_MS);
    }
    leds_blackout();
}

void leds_run_scan_animation_test()
{
    /* Mirrors GBox scan: cyan bounce across 3 LEDs, 2 round-trips */
    Serial.println("[led] scan test: cyan bounce, 2 trips");
    for (int trip = 0; trip < 2; ++trip)
    {
        for (int i = 0; i < 3; ++i)
        {
            leds_set_one(static_cast<uint8_t>(i), LedColors::CYAN);
            delay(SCAN_STEP_MS);
        }
        for (int i = 1; i >= 0; --i)
        {
            leds_set_one(static_cast<uint8_t>(i), LedColors::CYAN);
            delay(SCAN_STEP_MS);
        }
    }
    leds_blackout();
}

void leds_run_success_animation_test()
{
    /* Mirrors GBox success: green cascade then hold all green */
    Serial.println("[led] success test: green cascade");
    led_strip_fill(LedColors::OFF);
    for (int i = 0; i < 3; ++i)
    {
        leds_log_pixel(static_cast<uint8_t>(i), LedColors::GREEN_BRIGHT);
        led_strip_set(static_cast<uint16_t>(i), LedColors::GREEN_BRIGHT);
        led_strip_show();
        delay(CASCADE_STEP_MS);
    }
    delay(HOLD_MS);
    leds_blackout();
}

void leds_run_build_error_animation_test()
{
    /* Mirrors GBox build error: right LED red blink x3 then hold red */
    Serial.println("[led] build error test: red blink x3");
    for (int i = 0; i < 3; ++i)
    {
        leds_set_one(LED_BUILD, LedColors::RED);
        delay(FAST_BLINK_ON_MS);
        leds_blackout();
        delay(FAST_BLINK_OFF_MS);
    }
    leds_set_one(LED_BUILD, LedColors::RED);
    delay(HOLD_MS);
    leds_blackout();
}

void leds_run_empty_board_animation_test()
{
    /* Mirrors GBox empty board: right LED amber blink x2 then hold amber */
    Serial.println("[led] empty board test: amber blink x2");
    for (int i = 0; i < 2; ++i)
    {
        leds_set_one(LED_BUILD, LedColors::AMBER);
        delay(SLOW_BLINK_ON_MS);
        leds_blackout();
        delay(SLOW_BLINK_OFF_MS);
    }
    leds_set_one(LED_BUILD, LedColors::AMBER);
    delay(HOLD_MS);
    leds_blackout();
}

void leds_run_rf_error_animation_test()
{
    /* Mirrors GBox RF error: center red blink x3 then left green + center red */
    Serial.println("[led] rf error test: red blink x3, green+red hold");
    for (int i = 0; i < 3; ++i)
    {
        leds_set_one(LED_RADIO, LedColors::RED);
        delay(FAST_BLINK_ON_MS);
        leds_blackout();
        delay(FAST_BLINK_OFF_MS);
    }
    leds_set_two(LED_STATE, LedColors::GREEN, LED_RADIO, LedColors::RED);
    delay(HOLD_MS);
    leds_blackout();
}

/* Pure channel check, one channel at a time on the given LED, long
 * enough to read by eye. The wire order lives in the addLeds template
 * call in leds_begin (RGB, measured on this batch), so a swap here means
 * that order argument is wrong */
void leds_run_channel_order_test(uint8_t led)
{
    Serial.print("[led] channel order test: pure R, G, B on LED ");
    Serial.println(led);
    Serial.println("[led] expected: RED now, then GREEN, then BLUE");
    leds_set_one(led, LedColors::RED_PURE);
    Serial.println("[led] -> this must be RED (if not: channel order wrong)");
    delay(CHANNEL_HOLD_MS);
    leds_set_one(led, LedColors::GREEN_PURE);
    Serial.println("[led] -> this must be GREEN");
    delay(CHANNEL_HOLD_MS);
    leds_set_one(led, LedColors::BLUE_PURE);
    Serial.println("[led] -> this must be BLUE");
    delay(CHANNEL_HOLD_MS);
    leds_blackout();
}

void leds_run_power_on_cycle_animation()
{
#ifdef TEST_LED_CHANNEL_ORDER
    /* Pure channel check first: the only animation that exposes a wrong
     * color order immediately */
    leds_run_channel_order_test(LED_STATE);
#endif
    leds_run_scan_animation_test();
    leds_run_success_animation_test();
}

void leds_run_power_off_cycle_animation()
{
    leds_run_build_error_animation_test();
    leds_run_empty_board_animation_test();
    leds_run_rf_error_animation_test();
}

/* ==========================================
 * Interactive test menu (key 'l')
 * ========================================== */

static void leds_print_test_menu()
{
    Serial.println("   [led menu] 1 walk | 2 ch LED0 | 3 ch LED1 | 4 ch LED2");
    Serial.println("              5 scan | 6 success | 7 build err | 8 empty | 9 rf err");
    Serial.println("              0 all animations | q quit");
}

/* The menu runs its tests on demand, so the 5V LED rail must be up no
 * matter which application opened it (the shell idles with that rail off,
 * and a health cycle ends with it off) */
void leds_start_test_menu()
{
    Serial.println("--- LED TEST MENU ---");
    digitalWrite(PIN_MOSFET_5V_LEDS, LOW);
    delay(250);
    Serial.println("   5V LED rail ON for the menu duration");
    led_menu_active = true;
    leds_print_test_menu();
}

/* Closing gives the board back with the rail off: that is the shell rest
 * state (a health cycle ends with it off too), and the next menu entry
 * powers it again */
static void leds_stop_test_menu()
{
    leds_blackout();
    digitalWrite(PIN_MOSFET_5V_LEDS, HIGH);
    led_menu_active = false;
    Serial.println("   [led menu closed, 5V rail OFF]");
}

void leds_run_test_key(char key)
{
    /* Re-arm the rail before every test: any other path dropping the rail
     * would otherwise leave the tests lighting nothing */
    digitalWrite(PIN_MOSFET_5V_LEDS, LOW);

    switch (key)
    {
    case '1':
        leds_run_walk_test();
        break;
    case '2':
        leds_run_channel_order_test(0);
        break;
    case '3':
        leds_run_channel_order_test(1);
        break;
    case '4':
        leds_run_channel_order_test(2);
        break;
    case '5':
        leds_run_scan_animation_test();
        break;
    case '6':
        leds_run_success_animation_test();
        break;
    case '7':
        leds_run_build_error_animation_test();
        break;
    case '8':
        leds_run_empty_board_animation_test();
        break;
    case '9':
        leds_run_rf_error_animation_test();
        break;
    case '0':
        leds_run_power_on_cycle_animation();
        leds_run_power_off_cycle_animation();
        break;
    case 'q':
        leds_stop_test_menu();
        return;
    default:
        Serial.println("   [led menu] 1-4 = LEDs, 5-9 = animations, 0 = all, q = quit");
        return;
    }
    if (led_menu_active)
    {
        leds_print_test_menu(); /* the tests are chatty: reprint the prompt after them */
    }
}
