#pragma once

#include "CommandPacket.h" /* BOX_LED_COUNT */

#include <stdint.h>

/* The APA106 chain on the box, driven through FastLED. Both the production
 * box and the bench include this header, so a colour reads the same on the
 * two and the wire order lives in one place: this batch is wired RGB, which
 * FastLED needs told explicitly or red and green come out swapped */
constexpr uint16_t LED_STRIP_COUNT = static_cast<uint16_t>(BOX_LED_COUNT);

/* Full scale is harsh on a desk; a project may override it with
 * -D LED_STRIP_BRIGHTNESS=n */
#ifndef LED_STRIP_BRIGHTNESS
#define LED_STRIP_BRIGHTNESS 45
#endif

/* Named RGB colours for the status strip: the overloads below keep call sites
 * readable while the raw-channel overloads stay available for custom shades */
struct LedColor {
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

namespace LedColors
{
constexpr LedColor OFF{ 0, 0, 0 };
constexpr LedColor RED_DIM{ 50, 0, 0 };
constexpr LedColor RED{ 140, 0, 0 };
constexpr LedColor RED_BRIGHT{ 200, 0, 0 };
constexpr LedColor RED_PURE{ 255, 0, 0 };
constexpr LedColor GREEN_DIM{ 0, 50, 0 };
constexpr LedColor GREEN{ 0, 60, 0 };
constexpr LedColor GREEN_BRIGHT{ 0, 100, 0 };
constexpr LedColor GREEN_MAX{ 0, 160, 0 };
constexpr LedColor GREEN_PURE{ 0, 255, 0 };
constexpr LedColor BLUE{ 0, 0, 120 };
constexpr LedColor BLUE_DIM{ 0, 0, 30 };
constexpr LedColor BLUE_BRIGHT{ 0, 0, 180 };
constexpr LedColor BLUE_PURE{ 0, 0, 255 };
constexpr LedColor CYAN{ 0, 80, 80 };
constexpr LedColor AMBER{ 100, 60, 0 };
constexpr LedColor MAGENTA{ 120, 0, 120 };
constexpr LedColor YELLOW{ 180, 130, 0 };
constexpr LedColor WHITE{ 255, 255, 255 };
} /* namespace LedColors */

void led_strip_begin();
void led_strip_fill(LedColor color);
void led_strip_fill(uint8_t r, uint8_t g, uint8_t b);
void led_strip_set(uint16_t index, LedColor color);
void led_strip_set(uint16_t index, uint8_t r, uint8_t g, uint8_t b);
void led_strip_show();
