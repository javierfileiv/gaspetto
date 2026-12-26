#include "GBox.h"

#include "ActiveObject.h"
#include "Arduino.h"
#include "CommandPacket.h"
#include "Context.h"
#include "Events.h"
#include "PieceProgram.h"
#include "RadioController.h"
#include "RadioProtocol.h"
#include "led_strip.h"
#include "piece_decode.h"
#include "pin_definitions.h"

#include <Adafruit_ADS1X15.h>
#include <array>
#include <cstdint>
#ifdef ARDUINO
#include "BitBangWire.h"
#include "i2c3_bitbang.h"

#include <stm32f4xx_hal.h>
#include <usbd_cdc_if.h>
#include <usbd_if.h>

#endif
#include <Wire.h>

namespace
{
#ifndef GASPETTO_I2C_CLOCK_HZ
#define GASPETTO_I2C_CLOCK_HZ 100000
#endif

#ifndef GASPETTO_ADC_SAMPLES_PER_CHANNEL
#define GASPETTO_ADC_SAMPLES_PER_CHANNEL 18
#endif

#ifndef GASPETTO_ADC_MIN_VALID_SAMPLES
#define GASPETTO_ADC_MIN_VALID_SAMPLES 12
#endif

#ifndef GASPETTO_ADC_READ_RECOVERY_RETRIES
#define GASPETTO_ADC_READ_RECOVERY_RETRIES 1
#endif

#ifndef GASPETTO_ADC_CONVERSION_TIMEOUT_MS
#define GASPETTO_ADC_CONVERSION_TIMEOUT_MS 40
#endif

/* Piece thresholds come from the shared piece_thresholds.h, with their
 * static asserts. Only sampling and timing knobs stay defined here */

static_assert(GASPETTO_ADC_SAMPLES_PER_CHANNEL > 0,
              "GASPETTO_ADC_SAMPLES_PER_CHANNEL must be >= 1");
static_assert(GASPETTO_ADC_MIN_VALID_SAMPLES > 0, "GASPETTO_ADC_MIN_VALID_SAMPLES must be >= 1");
static_assert(GASPETTO_ADC_MIN_VALID_SAMPLES <= GASPETTO_ADC_SAMPLES_PER_CHANNEL,
              "GASPETTO_ADC_MIN_VALID_SAMPLES must be <= GASPETTO_ADC_SAMPLES_PER_CHANNEL");

constexpr uint8_t kChannelsPerAds = 4;
constexpr uint32_t kI2cClockHz = GASPETTO_I2C_CLOCK_HZ;
constexpr uint8_t kAdcSamplesPerChannel = GASPETTO_ADC_SAMPLES_PER_CHANNEL;
constexpr uint8_t kAdcMinValidSamples = GASPETTO_ADC_MIN_VALID_SAMPLES;
constexpr uint8_t kAdcReadRecoveryRetries = GASPETTO_ADC_READ_RECOVERY_RETRIES;
constexpr uint16_t kAdcConversionTimeoutMs = GASPETTO_ADC_CONVERSION_TIMEOUT_MS;

constexpr std::array<uint16_t, 4> kMuxByChannel = {
    ADS1X15_REG_CONFIG_MUX_SINGLE_0,
    ADS1X15_REG_CONFIG_MUX_SINGLE_1,
    ADS1X15_REG_CONFIG_MUX_SINGLE_2,
    ADS1X15_REG_CONFIG_MUX_SINGLE_3,
};

enum class AdsBus : uint8_t {
    BUS_1,
    BUS_3,
};

struct AdsDeviceConfig {
    AdsBus bus;
    uint8_t address;
    uint8_t slotBase;
};

#ifdef ARDUINO
BitBangWire gI2c3(I2C3_SDA_PIN, I2C3_SCL_PIN);
#else
TwoWire gI2c3;
#endif

/* Board slot wiring: slots 1-4 on the 0x4B module (ADDR->SCL), 5-8 on
 * 0x48 (ADDR->GND), 9-12 on 0x4A (ADDR->SDA), 13-16 on 0x49 (ADDR->VCC),
 * 17-20 on the bit-banged I2C3 bus. Mirrors kAdsTests of
 * arduino_box_hw_test and the PC mock slotBaseFor */
constexpr std::array<AdsDeviceConfig, 5> kAdsDevices = {
    AdsDeviceConfig{ AdsBus::BUS_1, 0x4B, 0 },  AdsDeviceConfig{ AdsBus::BUS_1, 0x48, 4 },
    AdsDeviceConfig{ AdsBus::BUS_1, 0x4A, 8 },  AdsDeviceConfig{ AdsBus::BUS_1, 0x49, 12 },
    AdsDeviceConfig{ AdsBus::BUS_3, 0x4A, 16 },
};

/* The idle panel is repainted at this cadence, and the alive link blinks with
 * this half-period: slow enough to read, fast enough to notice */
constexpr uint32_t kStatusPaintMs = 100;
constexpr uint32_t kLinkBlinkMs = 400;
/* The program's pixel blinks at this half-period while the car runs */
constexpr uint32_t kProgramBlinkMs = 500;
/* The car's end notice can be lost: the blink must not run forever. Fifteen
 * seconds covers a short program; a longer one needs this raised or scaled
 * with the command count */
constexpr uint32_t kProgramDoneTimeoutMs = 15000;
/* Wake a sleeping car before sending a command or program; it listens in
 * periodic RTC windows, so repeat the harmless VersionRequest until an
 * application answer proves it is awake and in its grace window */
constexpr uint32_t kCarWakeTimeoutMs = 5000;
constexpr uint32_t kCarWakePingMs = 200;
/* One step of the scan's cyan dot: the dot bounces for the whole scan and the
 * last frame is cleared when the scan returns */
constexpr uint32_t kScanAnimationStepMs = 120;
/* Sleep indication: blue blinks count down to STOP and confirm the wake */
constexpr uint32_t kSleepBlinkMs = 150;
/* The `state` command waits briefly for the car's Status answer after the
 * wake handshake, repeating the request in case one packet is lost */
constexpr uint32_t kCarStatusTimeoutMs = 800;
constexpr uint32_t kCarStatusPingMs = 200;

/* Expected LED behaviour, three APA106 pixels on the strip, bottom to top:
 * - boot health check: the bottom pixel lights solid green when every probe
 *   passes, solid red otherwise, holds ~1.5s then goes off
 * - board scan: a cyan dot bounces for the whole scan, then blackout
 * - program accepted: a green flash on the top pixel, the link's role
 * - build failed: the bottom pixel blinks red three times, then holds red
 * - empty board: the bottom pixel blinks amber twice, then holds amber
 * - RF send failed: the top pixel blinks red three times, then holds red
 *   with the bottom pixel green
 * - program done: two green pulses on all three, then holds the middle pixel
 *   green until the next scan or program as the player's completion feedback
 * - link indicator: the top pixel blinks green when alive, stays steady amber
 *   when unknown and steady red when lost; it stays steady green or red while
 *   a program runs
 * - sleep: all three pixels blink blue twice before STOP, and once on wake,
 *   then the idle status panel returns
 * Terminal states hold their pattern ~3s, then the box goes back to idle and
 * the rail keeps the button LED lit
 *
 * The strip is mounted vertically with index 0 at the top: the box sits at the
 * bottom, the car in the middle and the link at the top. If the strip is wired
 * the other way round, swapping these three constants is enough for every
 * animation to follow.
 */
constexpr uint8_t kLedLink = 0; /* top    : the radio link        */
constexpr uint8_t kLedCar = 1; /* middle : the car and its run   */
constexpr uint8_t kLedBuild = 2; /* bottom : the board and build   */

TwoWire &wireForAdsBus(AdsBus bus)
{
    return bus == AdsBus::BUS_1 ? Wire : gI2c3;
}

void recoverAdsBus(AdsBus bus)
{
    TwoWire &wire = wireForAdsBus(bus);

    wire.end();
    delay(5);

    if (bus == AdsBus::BUS_1) {
        Wire.setSCL(I2C1_SCL_PIN);
        Wire.setSDA(I2C1_SDA_PIN);
    } else {
        gI2c3.setSCL(I2C3_SCL_PIN);
        gI2c3.setSDA(I2C3_SDA_PIN);
    }

    wire.begin();
    wire.setClock(kI2cClockHz);
    delay(10);
}

bool readSingleEndedWithTimeout(Adafruit_ADS1115 &ads, uint8_t channel, int16_t &raw)
{
    if (channel >= kMuxByChannel.size()) {
        return false;
    }

    ads.startADCReading(kMuxByChannel[channel], false);
    const unsigned long startMs = millis();
    while (!ads.conversionComplete()) {
        if (millis() - startMs > kAdcConversionTimeoutMs) {
            return false;
        }
        delay(1);
    }

    raw = ads.getLastConversionResults();
    return true;
}

const char *busName(AdsBus bus)
{
    return bus == AdsBus::BUS_1 ? "I2C1" : "I2C3";
}

const char *stateName(StateId state)
{
    return state == StateId::PROCESSING ? "PROCESSING" : "IDLE";
}

const char *linkStateName(LinkMonitor::State state)
{
    switch (state) {
    case LinkMonitor::State::Alive:
        return "Alive";
    case LinkMonitor::State::Lost:
        return "Lost";
    case LinkMonitor::State::Unknown:
    default:
        return "Unknown";
    }
}

const char *movementName(uint8_t movement)
{
    switch (movement) {
    case 1:
        return "FORWARD";
    case 2:
        return "BACKWARD";
    case 3:
        return "TURN_RIGHT";
    case 4:
        return "TURN_LEFT";
    case 0:
    default:
        return "IDLE";
    }
}
}

GBox::GBox(Context &ctx)
        : GenericActiveObject()
        , _ctx(ctx)
        , lastScan{}
        , initialized_(false)
        , programRunning_(false)
        , programDone_(false)
        , programAnimMs_(0)
        , programStartedMs_(0)
        , programAnimStep_(0)
        , systemOk_(true)
        , lastVersionSeenMs_(0)
        , statusPaintedMs_(0)
        , lastActivityMs_(0)
        , lastDebounceTime_(0)
        , isScanning_(false)
{
    initMachine(StateId::IDLE, ctx.idleState);
    initMachine(StateId::PROCESSING, ctx.processingState);
}

void GBox::init(StateId initialStateId)
{
    lastActivityMs_ = millis();
    GenericActiveObject::init(initialStateId);
}

int GBox::postEvent(Event evt)
{
    lastActivityMs_ = millis();
    if (_ctx.mainEventQueue) {
        _ctx.mainEventQueue->enqueue(evt);
        return 0;
    }
    return -1;
}

void GBox::noteActivity(uint32_t nowMs)
{
    lastActivityMs_ = nowMs;
}

void GBox::work()
{
    const uint32_t now = millis();
    if (programRunning_ || getCurrentStateId() != StateId::IDLE || isScanning_) {
        lastActivityMs_ = now;
    }

    /* The box is the receiver of the pair: telemetry, logs and version
     * requests arrive on _box_ and are answered or printed here. Reading one
     * packet per pass keeps the chip acknowledged without delaying the state
     * machine, and it is also what makes the car's log writes cheap */
    if (_ctx.radioController != nullptr) {
        _ctx.radioController->processRadio();
    }

    /* The breath and the idle panel run from the loop, so the box stays
     * responsive while the car drives the program */
    serviceProgramAnimation();
    serviceLink();
    serviceStatus();

    if (_ctx.mainEventQueue && !_ctx.mainEventQueue->IsEmpty()) {
        Event evt;

        StateType *currentState = states[static_cast<uint8_t>(currentStateIndex)];
        _ctx.mainEventQueue->dequeue(evt);
        currentState->processEvent(evt);
        lastActivityMs_ = millis();
    }

    serviceSleep();
}

void GBox::enterLowPowerMode()
{
#ifdef LOW_POWER_MODE
    prepareForStop();
#ifndef ARDUINO
    LOGLN("Entering low-power mode...\n");
    if (lowPowerCallback_) {
        lowPowerCallback_();
    }
    restoreFromStop();
#else
    /* A press during the two-blue warning cancels the sleep: waking up now
     * would otherwise leave the button press consumed by the WFI wake */
    if (digitalRead(PIN_WAKE_BUTTON) == LOW) {
        LOGLN("GBox: button pressed during sleep warning, staying awake.");
        runWakeAnimation();
        lastActivityMs_ = millis();
        return;
    }

    if (_ctx.radioController != nullptr) {
        _ctx.radioController->powerDown();
    }

    /* Let the rails' release settle before arming the wake line, then hand
     * the USB port over explicitly: STOP stops the peripheral clocks without
     * resetting the GPIO configuration */
    delayMs(50);
    USB_OTG_GlobalTypeDef *otg = reinterpret_cast<USB_OTG_GlobalTypeDef *>(USB_OTG_FS);
    USB_OTG_DeviceTypeDef *usbDev = reinterpret_cast<USB_OTG_DeviceTypeDef *>(
            reinterpret_cast<uint32_t>(otg) + USB_OTG_DEVICE_BASE);
    usbDev->DCTL |= USB_OTG_DCTL_SDIS;
    delayMs(50);

    /* Drop pending edges: the rail switch and USB detach can couple a spike
     * into PB9, and a stale pending bit would wake the WFI immediately */
    EXTI->PR = 0xFFFFFFFFUL;
    HAL_SuspendTick();
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    restoreFromStop();
#endif
#else
    /* Stop is not implemented yet, so the 5V rail stays up and the button's
     * LED stays lit; only the pixel chain is cleared. The chaser keeps its
     * own rail while the car runs the program */
    if (!programRunning_) {
        blackoutLeds();
    }
#endif
}

void GBox::debounceAndEnqueue(Event &evt, unsigned long currentTime)
{
#ifdef ARDUINO
    if (currentTime - lastDebounceTime_ > debounceDelay) {
        lastDebounceTime_ = currentTime;
        lastActivityMs_ = currentTime;
        if (!_ctx.mainEventQueue->IsFull()) {
            _ctx.mainEventQueue->enqueue(evt);
            LOGLN("Exiting low-power mode...\n");
        } else {
            LOGLN("Event queue is full! Unable to enqueue event.\n");
        }
    }
#else
    lastActivityMs_ = currentTime;
    if (!_ctx.mainEventQueue->IsFull()) {
        postEvent(evt);
    } else {
        LOGLN("Event queue is full! Unable to enqueue event.\n");
    }
#endif
}

void GBox::serviceSleep()
{
#ifdef LOW_POWER_MODE
    const uint32_t now = millis();
#ifdef ARDUINO
    /* Keep awake while a USB host has the CDC port configured and open */
    if (CDC_connected()) {
        lastActivityMs_ = now;
        return;
    }
#endif
    if (programRunning_ || getCurrentStateId() != StateId::IDLE || isScanning_) {
        lastActivityMs_ = now;
        return;
    }
    if ((now - lastActivityMs_) < GBOX_SLEEP_AFTER_MS) {
        return;
    }
    enterLowPowerMode();
#endif
}

bool GBox::routeForSlot(std::size_t slot, AdsRouteInfo &route)
{
    for (const AdsDeviceConfig &device : kAdsDevices) {
        const std::size_t slotBase = static_cast<std::size_t>(device.slotBase);
        const std::size_t slotEnd = slotBase + kChannelsPerAds;
        if (slot >= slotBase && slot < slotEnd) {
            route.usesI2c3 = device.bus == AdsBus::BUS_3;
            route.address = device.address;
            route.channel = static_cast<uint8_t>(slot - slotBase);
            return true;
        }
    }

    return false;
}

void GBox::initHardware()
{
    if (initialized_) {
        return;
    }

    configurePins();
    Wire.setSCL(I2C1_SCL_PIN);
    Wire.setSDA(I2C1_SDA_PIN);
    Wire.begin();
    Wire.setClock(kI2cClockHz);

    gI2c3.setSCL(I2C3_SCL_PIN);
    gI2c3.setSDA(I2C3_SDA_PIN);
    gI2c3.begin();

    /* The APA106 ignores frames while unpowered: bring the 5V LED rail up
     * and let it settle before the first FastLED frame. It stays up while
     * awake so the health check, status panel and button LED are visible */
    setLedRailEnabled(true);
    delayMs(50);
    led_strip_begin();

    if (_ctx.radioController != nullptr) {
        _ctx.radioController->init();
    }
    initialized_ = true;
    LOGLN("GBox: hardware initialized.");
}

bool GBox::runHealthCheck()
{
#ifdef ARDUINO
    bool allOk = true;

    /* Power up the ADS1115 modules on the 3V3 rail before probing. */
    setSensorRailEnabled(true);
    delay(250); /* Let the rail settle, as on the bench */

    /* The bus was initialized while the ADS modules were unpowered: reset it
     * now that the rail is up, or the first probes see a stuck controller
     * while a later scan succeeds after Adafruit re-initializes the bus */
    recoverAdsBus(AdsBus::BUS_1);

    LOGLN("--- Hardware health check ---");

    /* Probe I2C1: 4 ADS1115 addresses, slot order 0x4B..0x49. */
    constexpr uint8_t kI2c1Addresses[] = { 0x4B, 0x48, 0x4A, 0x49 };
    for (uint8_t addr : kI2c1Addresses) {
        Wire.beginTransmission(addr);
        bool ack = (Wire.endTransmission() == 0);
        LOG("I2C1 0x");
        LOG(addr, HEX);
        LOG(": ");
        LOGLN(ack ? "[OK]" : "[FAIL]");
        if (!ack)
            allOk = false;
    }

    /* Probe I2C3: 1 ADS1115 via bit-bang. */
    bool i2c3Ok = i2c3_bb_probe(0x4A);
    LOG("I2C3 0x4A: ");
    LOGLN(i2c3Ok ? "[OK]" : "[FAIL]");
    if (!i2c3Ok)
        allOk = false;

    /* Check radio. */
    bool radioOk = false;
    if (_ctx.radioController != nullptr) {
        radioOk = _ctx.radioController->isChipConnected();
    }
    LOG("nRF24: ");
    LOGLN(radioOk ? "[OK]" : "[FAIL]");
    if (!radioOk)
        allOk = false;

    LOGLN("--- Check complete ---");

    systemOk_ = allOk;
    showHealthStatus(allOk);
    setSensorRailEnabled(false);
    return allOk;
#else
    systemOk_ = true;
    return true;
#endif
}

void GBox::showHealthStatus(bool ok)
{
    if (ok) {
        led_strip_set(kLedBuild, LedColors::GREEN_DIM); /* Green. */
    } else {
        led_strip_set(kLedBuild, LedColors::RED_DIM); /* Red. */
    }
    led_strip_show();
    delayMs(1500);
    led_strip_set(kLedBuild, LedColors::OFF);
    led_strip_show();
}

#ifndef ARDUINO
/* Used for command injection in emulation mode. */
void GBox::injectBoardPieces(const BoxBoardPieces &boardPieces)
{
    for (std::size_t index = 0; index < BOX_TOTAL_SLOTS; ++index) {
        Adafruit_ADS1115::setRawValue(
                index, static_cast<int16_t>(piece_raw_for_slot(static_cast<uint8_t>(index),
                                                               boardPieces[index])));
    }
    LOGLN("GBox: board pieces injected.");
}

/* Used for command injection in emulation mode. */
void GBox::injectRawAdcValues(const std::array<uint16_t, BOX_TOTAL_SLOTS> &rawValues)
{
    for (std::size_t index = 0; index < BOX_TOTAL_SLOTS; ++index) {
        Adafruit_ADS1115::setRawValue(index, static_cast<int16_t>(rawValues[index]));
    }
    LOGLN("GBox: raw ADC values injected.");
}
#endif

void GBox::restoreFromStop()
{
    SystemClock_Config();
#ifdef ARDUINO
    HAL_ResumeTick();
    USBD_reenumerate();
    if (_ctx.radioController != nullptr) {
        _ctx.radioController->powerUp();
    }
#endif
    runWakeAnimation();
    lastActivityMs_ = millis();
    LOGLN("GBox: wake-up sequence complete.");
}

void GBox::SystemClock_Config()
{
#ifdef ARDUINO
    USBD_SystemClockConfigFromResume();
#else
    LOGLN("SystemClock_Config(): emulated clock tree restored after STOP.");
#endif
}

void GBox::runSleepWarningAnimation()
{
    setLedRailEnabled(true);
    delayMs(50);
    for (int blink = 0; blink < 2; ++blink) {
        led_strip_fill(LedColors::BLUE);
        led_strip_show();
        delayMs(kSleepBlinkMs);
        led_strip_fill(LedColors::OFF);
        led_strip_show();
        delayMs(kSleepBlinkMs);
    }
}

void GBox::runWakeAnimation()
{
    setLedRailEnabled(true);
    delayMs(50);
    led_strip_fill(LedColors::BLUE);
    led_strip_show();
    delayMs(kSleepBlinkMs);
    led_strip_fill(LedColors::OFF);
    led_strip_show();
    delayMs(kSleepBlinkMs);
}

void GBox::configurePins()
{
    pinMode(PIN_MOSFET_5V_LEDS, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_MOSFET_5V_LEDS, HIGH);

    pinMode(PIN_MOSFET_3V3_SENSORS, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_MOSFET_3V3_SENSORS, HIGH);

    pinMode(PIN_LED_DATA, OUTPUT);
    digitalWrite(PIN_LED_DATA, LOW);

    pinMode(PIN_WAKE_BUTTON, INPUT_PULLUP);
}

void GBox::printState()
{
    const uint32_t now = millis();

    LOG(F("Box: state="));
    LOG(stateName(getCurrentStateId()));
    LOG(F(", system="));
    LOG(systemOk_ ? F("OK") : F("FAIL"));
    LOG(F(", scan="));
    LOG(isScanning_ ? F("yes") : F("no"));
    LOG(F(", program="));
    if (programRunning_) {
        LOG(F("running"));
    } else if (programDone_) {
        LOG(F("done"));
    } else {
        LOG(F("idle"));
    }
    LOGLN();

    const bool spiOk = _ctx.radioController != nullptr && _ctx.radioController->isChipConnected();
    LOG(F("Box SPI: "));
    LOGLN(spiOk ? F("OK (nRF24 register read)") : F("FAIL (nRF24 no answer)"));

    const bool quiet = _ctx.radioController != nullptr && _ctx.radioController->isQuiet();
    LOG(F("Box radio: "));
    LOG(spiOk ? F("OK") : F("FAIL"));
    LOG(F(", quiet="));
    LOG(quiet ? F("yes") : F("no"));
    LOG(F(", link="));
    LOG(linkStateName(linkMonitor_.state()));
    const uint32_t answerMs = linkMonitor_.lastAnswerMs();
    if (answerMs == 0) {
        LOGLN(F(", no answer yet"));
    } else {
        LOG(F(", last answer "));
        LOG(now - answerMs);
        LOGLN(F(" ms ago"));
    }

    /* The sensor rail is off while idle: bring it up and let the ADS modules
     * settle before probing each address, then release it again */
    setSensorRail(true);
    delayMs(250);
    recoverAdsBus(AdsBus::BUS_1);
    constexpr uint8_t kI2c1Addresses[] = { 0x4B, 0x48, 0x4A, 0x49 };

    LOG(F("Box I2C1:"));
    for (uint8_t address : kI2c1Addresses) {
        Wire.beginTransmission(address);
        const bool ok = Wire.endTransmission() == 0;
        LOG(F(" 0x"));
        LOG(address, HEX);
        LOG(ok ? F("=OK") : F("=FAIL"));
    }
    LOGLN();

#ifdef ARDUINO
    const bool i2c3Ok = i2c3_bb_probe(0x4A);
#else
    const bool i2c3Ok = true;
#endif
    LOG(F("Box I2C3: 0x4A="));
    LOGLN(i2c3Ok ? F("OK") : F("FAIL"));
    setSensorRail(false);
}

void GBox::printCarStatus(const CarStatusPacket &status)
{
    LOG(F("Car: state="));
    LOG(stateName(static_cast<StateId>(status.state)));
    LOG(F(", movement="));
    LOG(movementName(status.movement));
    LOG(F(", speed="));
    LOG(static_cast<int>(status.speed));
    LOG(F(", trim="));
    LOG(static_cast<int>(status.trim));
    LOG(F(", queues="));
    LOG(static_cast<int>(status.mainQueue));
    LOG(F("/"));
    LOGLN(static_cast<int>(status.priorityQueue));
}

bool GBox::printCarState()
{
    if (_ctx.radioController == nullptr) {
        LOGLN(F("Car: radio controller unavailable"));
        return false;
    }

    if (!waitCarAwake()) {
        LOGLN(F("Car: no answer (wake timeout)"));
        return false;
    }

    const uint32_t previous = _ctx.radioController->carStatusSequence();
    const uint32_t started = millis();
    uint32_t lastRequest = started - kCarStatusPingMs;

    while ((millis() - started) < kCarStatusTimeoutMs) {
        const uint32_t now = millis();

        if ((now - lastRequest) >= kCarStatusPingMs) {
            CarStatusPacket request = {};

            lastRequest = now;
            request.tag = static_cast<uint8_t>(PacketTag::StatusRequest);
            _ctx.radioController->sendBuffer(&request, sizeof(request));
        }

        _ctx.radioController->processRadio();
        if (_ctx.radioController->carStatusSequence() != previous) {
            printCarStatus(_ctx.radioController->carStatus());
            return true;
        }
        delayMs(1);
    }

    LOGLN(F("Car: no answer (status timeout)"));
    return false;
}

void GBox::setSensorRailEnabled(bool enabled)
{
    setSensorRail(enabled);
    LOG(enabled ? "3.3V sensor rail ON" : "3.3V sensor rail OFF");
    LOGLN();
}

void GBox::setSensorRail(bool enabled)
{
    digitalWrite(PIN_MOSFET_3V3_SENSORS, enabled ? LOW : HIGH);
}

void GBox::setLedRailEnabled(bool enabled)
{
    digitalWrite(PIN_MOSFET_5V_LEDS, enabled ? LOW : HIGH);
    LOG(enabled ? "5V LED rail ON (PB1 pulled low)" : "5V LED rail OFF (PB1 released)");
    LOGLN();
}

void GBox::blackoutLeds()
{
    led_strip_fill(LedColors::OFF);
    led_strip_show();
    LOGLN("LEDs: blackout.");
}

void GBox::delayMs(int ms) const
{
    delay(ms);
}

void GBox::startScanAnimation()
{
    programDone_ = false;
    setLedRailEnabled(true);
    delayMs(50);

    scanAnimStartMs_ = millis();
    scanAnimLastStep_ = 0xFFFFFFFFU;
    scanAnimActive_ = true;
    updateScanAnimation();
}

void GBox::updateScanAnimation()
{
    if (!scanAnimActive_) {
        return;
    }

    const uint32_t step = (millis() - scanAnimStartMs_) / kScanAnimationStepMs;
    if (step == scanAnimLastStep_) {
        return;
    }
    scanAnimLastStep_ = step;

    /* Bounce 0 -> 1 -> 2 -> 1, so the dot climbs and falls without a pause.
     * The strip stays lit for the whole scan; stopScanAnimation clears it */
    uint8_t position = static_cast<uint8_t>(step % 4U);
    if (position == 3U) {
        position = 1U;
    }
    led_strip_fill(LedColors::OFF);
    led_strip_set(position, LedColors::CYAN);
    led_strip_show();
}

void GBox::stopScanAnimation()
{
    if (!scanAnimActive_) {
        return;
    }
    scanAnimActive_ = false;
    blackoutLeds();
}

void GBox::runSuccessAnimation()
{
    setLedRailEnabled(true);
    /* An acknowledged send says the link works, which is the top pixel's
     * role: the other two keep their own meaning. A short flash is enough,
     * and the yellow breath follows at once while the car drives */
    led_strip_fill(LedColors::OFF);
    led_strip_set(kLedLink, LedColors::GREEN_BRIGHT);
    led_strip_show();
    delayMs(150);
}

void GBox::runBuildErrorAnimation()
{
    setLedRailEnabled(true);
    /* The bottom pixel blinks red ×3, then holds: building the program is the
     * box's job, so the failure sits on its own pixel */
    for (int blink = 0; blink < 3; ++blink) {
        led_strip_fill(LedColors::OFF);
        led_strip_set(kLedBuild, LedColors::RED);
        led_strip_show();
        delayMs(90);
        blackoutLeds();
        delayMs(45);
    }
    led_strip_set(kLedBuild, LedColors::RED);
    led_strip_show();
    /* Long enough to read the colour, short enough that the button still works */
    delayMs(3000);
}

void GBox::runEmptyBoardAnimation()
{
    setLedRailEnabled(true);
    /* The bottom pixel blinks amber ×2, then holds: there was nothing on the
     * board to build from */
    for (int blink = 0; blink < 2; ++blink) {
        led_strip_fill(LedColors::OFF);
        led_strip_set(kLedBuild, LedColors::AMBER);
        led_strip_show();
        delayMs(200);
        blackoutLeds();
        delayMs(100);
    }
    led_strip_set(kLedBuild, LedColors::AMBER);
    led_strip_show();
    /* Long enough to read the colour, short enough that the button still works */
    delayMs(3000);
}

void GBox::runRfErrorAnimation()
{
    setLedRailEnabled(true);
    /* The top pixel blinks red ×3, then holds red with the bottom pixel
     * green: the board is fine, the link is not */
    for (int blink = 0; blink < 3; ++blink) {
        led_strip_fill(LedColors::OFF);
        led_strip_set(kLedLink, LedColors::RED);
        led_strip_show();
        delayMs(90);
        blackoutLeds();
        delayMs(45);
    }
    led_strip_set(kLedBuild, LedColors::GREEN);
    led_strip_set(kLedLink, LedColors::RED);
    led_strip_show();
    /* Long enough to read the colour, short enough that the button still works */
    delayMs(3000);
}

void GBox::runProgramDoneAnimation()
{
    programRunning_ = false;
    programDone_ = true;
    setLedRailEnabled(true);
    delayMs(50);

    /* Two green pulses, then hold: the car finished the batch it was given.
     * Unlike the acknowledgement, this is the real end of the program, and
     * the held frame stays lit until the next scan or program */
    for (int pulse = 0; pulse < 2; ++pulse) {
        led_strip_fill(LedColors::OFF);
        for (uint16_t i = 0; i < LED_STRIP_COUNT; ++i) {
            led_strip_set(i, LedColors::GREEN_BRIGHT);
        }
        led_strip_show();
        delayMs(300);
        blackoutLeds();
        delayMs(150);
    }
    for (uint16_t i = 0; i < LED_STRIP_COUNT; ++i) {
        led_strip_set(i, LedColors::GREEN_BRIGHT);
    }
    led_strip_show();
    delayMs(1500);
}

bool GBox::scanSlots()
{
    enum class DeviceScanState : uint8_t { NotTested = 0, Ok = 1, Fail = 2 };

    std::array<DeviceScanState, kAdsDevices.size()> deviceStates{};
    std::size_t failedDevice = kAdsDevices.size();
    bool scanOk = true;

    /* Starting from INVALID keeps an abort from leaving stale readings from
     * the previous scan in the untouched slots */
    for (auto &reading : lastScan) {
        reading.rawValue = 0;
        reading.piece = BoxPieceId::INVALID;
    }

    for (std::size_t deviceIndex = 0; deviceIndex < kAdsDevices.size() && scanOk; ++deviceIndex) {
        const AdsDeviceConfig &device = kAdsDevices[deviceIndex];
        Adafruit_ADS1115 ads;
        TwoWire &deviceWire = wireForAdsBus(device.bus);

        if (!ads.begin(device.address, &deviceWire)) {
            deviceStates[deviceIndex] = DeviceScanState::Fail;
            failedDevice = deviceIndex;
            scanOk = false;
            LOG("ADS init failed [");
            LOG(busName(device.bus));
            LOG(" addr=0x");
            LOG(device.address, HEX);
            LOGLN("]");
            continue;
        }

        ads.setGain(GAIN_ONE);
        for (uint8_t channel = 0; channel < kChannelsPerAds && scanOk; ++channel) {
            const std::size_t slot = static_cast<std::size_t>(device.slotBase) + channel;
            updateScanAnimation();
            bool readOk = false;
            uint16_t rawU16 = 0;
            uint8_t attemptUsed = 0;
            uint8_t bestValidSamples = 0;
            uint8_t timeoutCount = 0;
            uint8_t negativeCount = 0;

            for (uint8_t recoveryAttempt = 0; recoveryAttempt <= kAdcReadRecoveryRetries;
                 ++recoveryAttempt) {
                uint32_t sum = 0;
                uint8_t validSamples = 0;

                for (uint8_t sample = 0; sample < kAdcSamplesPerChannel; ++sample) {
                    int16_t raw = 0;
                    const bool sampleOk = readSingleEndedWithTimeout(ads, channel, raw);
                    updateScanAnimation();
                    if (!sampleOk) {
                        ++timeoutCount;
                        continue;
                    }

                    if (raw >= 0) {
                        sum += static_cast<uint16_t>(raw);
                        ++validSamples;
                    } else {
                        ++negativeCount;
                    }
                }

                if (validSamples > bestValidSamples) {
                    bestValidSamples = validSamples;
                }

                if (validSamples >= kAdcMinValidSamples) {
                    rawU16 = static_cast<uint16_t>(sum / validSamples);
                    readOk = true;
                    attemptUsed = recoveryAttempt;
                    break;
                }

                if (recoveryAttempt < kAdcReadRecoveryRetries) {
                    LOG("ADC retry [");
                    LOG(busName(device.bus));
                    LOG(" addr=0x");
                    LOG(device.address, HEX);
                    LOG(" ch=");
                    LOG(static_cast<int>(channel));
                    LOG("] valid=");
                    LOG(validSamples);
                    LOG("/");
                    LOG(kAdcSamplesPerChannel);
                    LOG(" timeouts=");
                    LOG(timeoutCount);
                    LOG(" negatives=");
                    LOG(negativeCount);
                    LOGLN();

                    recoverAdsBus(device.bus);
                    if (!ads.begin(device.address, &deviceWire)) {
                        LOG("ADS re-init failed [");
                        LOG(busName(device.bus));
                        LOG(" addr=0x");
                        LOG(device.address, HEX);
                        LOGLN("]");
                        break;
                    }
                    ads.setGain(GAIN_ONE);
                }
            }

            lastScan[slot].rawValue = readOk ? rawU16 : 0;
            lastScan[slot].piece = readOk ? piece_decode(static_cast<uint8_t>(slot),
                                                         static_cast<int16_t>(rawU16)) :
                                            BoxPieceId::INVALID;

            LOG("Scan slot ");
            LOG(static_cast<int>(slot) + 1);
            LOG(" [");
            LOG(busName(device.bus));
            LOG(" addr=0x");
            LOG(device.address, HEX);
            LOG(" ch=");
            LOG(static_cast<int>(channel));
            LOG("]");
            if (readOk) {
                LOG(": ADC(avg)=");
                LOG(lastScan[slot].rawValue);
                LOG(" samples=");
                LOG(bestValidSamples);
                LOG("/");
                LOG(kAdcSamplesPerChannel);
                LOG(" attempt=");
                LOG(attemptUsed + 1);
                LOG(" => ");
                LOGLN(pieceToString(lastScan[slot].piece));
            } else {
                deviceStates[deviceIndex] = DeviceScanState::Fail;
                failedDevice = deviceIndex;
                scanOk = false;
                LOG(": ADC read failed valid=");
                LOG(bestValidSamples);
                LOG("/");
                LOG(kAdcSamplesPerChannel);
                LOG(" timeouts=");
                LOG(timeoutCount);
                LOG(" negatives=");
                LOG(negativeCount);
                LOGLN(" => INVALID");
            }

            /* A program already running keeps its breath: the slot reads block
             * the loop, and freezing the strip for the whole scan would look
             * like the car stopped */
            serviceProgramAnimation();
        }

        if (scanOk) {
            deviceStates[deviceIndex] = DeviceScanState::Ok;
        }
    }

    if (!scanOk) {
        LOG("GBox: scan stopped at ");
        LOG(busName(kAdsDevices[failedDevice].bus));
        LOG(" 0x");
        LOG(kAdsDevices[failedDevice].address, HEX);
        LOGLN("; ADS status:");
        for (std::size_t deviceIndex = 0; deviceIndex < kAdsDevices.size(); ++deviceIndex) {
            LOG("  ");
            LOG(busName(kAdsDevices[deviceIndex].bus));
            LOG(" 0x");
            LOG(kAdsDevices[deviceIndex].address, HEX);
            LOG(": ");
            switch (deviceStates[deviceIndex]) {
            case DeviceScanState::Ok:
                LOGLN("OK");
                break;
            case DeviceScanState::Fail:
                LOGLN("FAIL");
                break;
            case DeviceScanState::NotTested:
            default:
                LOGLN("not tested");
                break;
            }
        }
        systemOk_ = false;
        return false;
    }

    /* The scan already probed every ADS device and all twenty channels; the
     * only health component left is the radio chip itself, read in one SPI
     * transaction after the scan instead of delaying the slot walk. A cable
     * reconnected after boot then recovers the board status without a reset */
    bool radioOk = false;
    if (_ctx.radioController != nullptr) {
        radioOk = _ctx.radioController->isChipConnected();
    }
    if (!radioOk) {
        LOGLN("GBox: scan health failed: nRF24 not answering");
    }
    systemOk_ = radioOk;
    return systemOk_;
}

bool GBox::buildProgram(ProgramPacket &packet, bool &isEmpty)
{
    BoxBoardPieces boardPieces = {};

    for (std::size_t slot = 0; slot < BOX_TOTAL_SLOTS; ++slot) {
        boardPieces[slot] = lastScan[slot].piece;
    }

    const bool built = buildProgramFromPieces(boardPieces, packet, isEmpty);
    if (!built) {
        if (isEmpty) {
            LOGLN("Board scan produced an empty program.");
        } else {
            LOGLN("Program build failed due to an invalid token.");
        }
        return false;
    }

    LOG("Program pieces: main=");
    LOG(packet.mainCount);
    LOG(" loop=");
    LOG(packet.loopCount);
    LOGLN();
    return true;
}

bool GBox::sendProgram(const ProgramPacket &program)
{
    if (_ctx.radioController == nullptr) {
        LOGLN("Radio controller unavailable.");
        return false;
    }

    if (program.mainCount == 0 || program.mainCount > BOX_MAIN_SLOTS ||
        program.loopCount > BOX_LOOP_SLOTS) {
        LOGLN("Invalid program, nothing to send.");
        return false;
    }

    const bool wasRunning = programRunning_;
    ProgramPacket packet = program;

    packet.tag = static_cast<uint8_t>(PacketTag::Program);

    LOG("Sending program main=");
    LOG(packet.mainCount);
    LOG(" loop=");
    LOGLN(packet.loopCount);

    if (!waitCarAwake()) {
        LOGLN("Program refused; the car did not answer the wake ping.");
        programRunning_ = false;
        return false;
    }

    if (!_ctx.radioController->sendBuffer(&packet, sizeof(packet))) {
        /* The car may have received the payload even when the acknowledge
         * never came back, so clear it rather than risk a program the box
         * believes it did not send */
        LOGLN("Program refused; clearing the car queue.");
        sendClearQueueCommand();
        programRunning_ = false;
        return false;
    }

    /* An appended program extends the run, so the cap restarts with every
     * accepted send instead of expiring mid-program */
    programStartedMs_ = millis();

    if (!wasRunning) {
        programAnimMs_ = millis();
        programAnimStep_ = 0;
    }
    programDone_ = false;

    programRunning_ = true;
    return true;
}

void GBox::serviceProgramAnimation()
{
    if (!programRunning_) {
        return;
    }

    const uint32_t now = millis();

    /* The end notice never came and the car stopped answering: stop
     * pretending it is still working. Every answer pushes the cap, so only a
     * car that has gone silent trips it */
    if ((now - programStartedMs_) >= kProgramDoneTimeoutMs) {
        programRunning_ = false;
        led_strip_set(kLedCar, LedColors::OFF);
        led_strip_show();
        LOGLN("ProgramDone timeout, the yellow blink stops here.");
        return;
    }

    if ((now - programAnimMs_) < kProgramBlinkMs) {
        return;
    }
    programAnimMs_ = now;

    /* The car's pixel is the one that speaks for the car: it blinks yellow
     * while the program runs, and the box and link pixels keep saying their
     * own state instead of being borrowed by the animation */
    const bool lit = (programAnimStep_ == 0);

    led_strip_set(kLedCar, lit ? LedColors::YELLOW : LedColors::OFF);
    led_strip_show();
    programAnimStep_ = static_cast<uint8_t>((programAnimStep_ + 1U) % 2U);
}

void GBox::serviceLink()
{
    if (_ctx.radioController == nullptr) {
        return;
    }

    const uint32_t now = millis();

    /* RadioController stamps every version answer, including the manual
     * `car` one: a new stamp is the proof the car is still there, and the
     * monitor only needs the arrival time, not the request that caused it */
    const uint32_t answerMs = _ctx.radioController->lastVersionMs();
    if (answerMs != 0 && answerMs != lastVersionSeenMs_) {
        lastVersionSeenMs_ = answerMs;
        linkMonitor_.noteAnswer(answerMs);

        /* The car answers while it drives, and it says whether it still has
         * commands queued: while it is busy, each answer pushes the cap so a
         * long program keeps its yellow. Once it reports idle, the cap runs
         * again and stops a blink whose ProgramDone was lost */
        if (programRunning_ && _ctx.radioController->peerBusy()) {
            programStartedMs_ = now;
        }
    }

    if (!linkMonitor_.service(now)) {
        return;
    }

    VersionPacket request = {};

    request.tag = static_cast<uint8_t>(PacketTag::VersionRequest);
    _ctx.radioController->sendBuffer(&request, sizeof(request));
}

void GBox::serviceStatus()
{
    const uint32_t now = millis();
    if ((now - statusPaintedMs_) < kStatusPaintMs) {
        return;
    }
    statusPaintedMs_ = now;

    const LinkMonitor::State linkState = linkMonitor_.state();

    /* Bottom pixel: the board itself, green after a passing health check */
    if (systemOk_) {
        led_strip_set(kLedBuild, LedColors::GREEN);
    } else {
        led_strip_set(kLedBuild, LedColors::RED);
    }

    /* Top pixel: the link, blinking green while alive and steady in its state
     * colour when unknown or lost; while a program runs it stays steady green
     * if the link is alive and red otherwise so the car animation is not
     * mistaken for a link fault */
    if (programRunning_) {
        if (linkState == LinkMonitor::State::Alive) {
            led_strip_set(kLedLink, LedColors::GREEN);
        } else {
            led_strip_set(kLedLink, LedColors::RED);
        }
    } else if (linkState == LinkMonitor::State::Alive) {
        if (((now / kLinkBlinkMs) % 2U) != 0U) {
            led_strip_set(kLedLink, LedColors::OFF);
        } else {
            led_strip_set(kLedLink, LedColors::GREEN);
        }
    } else if (linkState == LinkMonitor::State::Lost) {
        led_strip_set(kLedLink, LedColors::RED);
    } else {
        led_strip_set(kLedLink, LedColors::AMBER);
    }

    /* Middle pixel: the program animation owns it while the car works, and
     * the held green frame keeps the completion feedback after the end notice */
    if (programDone_) {
        led_strip_set(kLedCar, LedColors::GREEN);
    } else if (!programRunning_) {
        led_strip_set(kLedCar, LedColors::OFF);
    }

    led_strip_show();
}

void GBox::prepareForDfu()
{
    blackoutLeds();
    setLedRailEnabled(false);
    setSensorRailEnabled(false);
}

void GBox::prepareForStop()
{
    runSleepWarningAnimation();
#ifdef GBOX_STOP_TEST_LED
    /* Test-only override: keep the 5V LED rail up and mark the middle pixel
     * magenta so a stopped board remains visible. Never define this for a
     * real low-power STOP because the rail then stays powered. */
    setLedRailEnabled(true);
    delayMs(50);
    led_strip_fill(LedColors::OFF);
    led_strip_set(kLedCar, LedColors::MAGENTA);
    led_strip_show();
    setSensorRailEnabled(false);
    LOGLN("GBox: STOP mode armed with the middle test LED left magenta.");
#else
    prepareForDfu();
    LOGLN("GBox: STOP mode armed.");
#endif
}

const char *GBox::pieceToString(BoxPieceId piece) const
{
    switch (piece) {
    case BoxPieceId::EMPTY:
        return "EMPTY";
    case BoxPieceId::FORWARD:
        return "FORWARD";
    case BoxPieceId::BACKWARD:
        return "BACKWARD";
    case BoxPieceId::TURN_RIGHT:
        return "TURN_RIGHT";
    case BoxPieceId::TURN_LEFT:
        return "TURN_LEFT";
    case BoxPieceId::LOOP_CALL:
        return "LOOP_CALL";
    default:
        return "INVALID";
    }
}

bool GBox::sendClearQueueCommand()
{
    if (_ctx.radioController == nullptr) {
        LOGLN("Radio controller unavailable for clear queue command.");
        return false;
    }

    CommandPacket packet{};
    packet.count = 2;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_STOP);
    packet.commands[1] = static_cast<uint8_t>(CommandId::QUEUE_CLEAR);

    LOG("Sending MOTOR_STOP and clear queue command.");
    LOGLN();

    if (!waitCarAwake()) {
        LOGLN("Clear queue refused; the car did not answer the wake ping.");
        return false;
    }
    return _ctx.radioController->sendBuffer(&packet, sizeof(packet));
}

bool GBox::waitCarAwake()
{
#ifdef ARDUINO
    const uint32_t started = millis();
    const uint32_t previous = _ctx.radioController->lastVersionMs();
    uint32_t lastPing = started - kCarWakePingMs;

    while ((millis() - started) < kCarWakeTimeoutMs) {
        const uint32_t now = millis();

        if ((now - lastPing) >= kCarWakePingMs) {
            VersionPacket request = {};

            lastPing = now;
            request.tag = static_cast<uint8_t>(PacketTag::VersionRequest);
            _ctx.radioController->sendBuffer(&request, sizeof(request));
        }

        _ctx.radioController->processRadio();
        const uint32_t answer = _ctx.radioController->lastVersionMs();
        if (answer != 0 && answer != previous) {
            return true;
        }
        delay(1);
    }
    return false;
#else
    return true;
#endif
}

bool GBox::isCurrentlyScanning() const
{
    return isScanning_;
}

void GBox::startScanning()
{
    isScanning_ = true;
    LOGLN("Scanning started.");
}

void GBox::interruptScanning()
{
    isScanning_ = false;
    LOGLN("Scanning interrupted by button press.");
}
