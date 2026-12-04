#pragma once

#include <stdint.h>

class RF24;

/* The PC streams a binary image on the serial port: a 0x01 start byte, the
 * image length and its CRC32, then the image itself. The relay turns it into
 * OTA packets and passes the car's own log fragments to the sink as they
 * arrive */
constexpr uint8_t kOtaStart = 0x01;

using OtaLogSink = void (*)(uint8_t pipe, const uint8_t *payload);

/* Called while the relay waits, so the caller can animate its LEDs: bytes
 * taken so far against the announced length (both zero until the header is
 * parsed) */
using OtaTick = void (*)(uint32_t received, uint32_t total);

/* ota_run_stream(): relay one image from the serial port; true when the car
 * accepted it and will restart */
bool ota_run_stream(RF24 &radio, OtaLogSink sink, OtaTick tick);

/* ota_run_self_test(): send a tiny dummy image, framing check only */
void ota_run_self_test(RF24 &radio, OtaTick tick);
