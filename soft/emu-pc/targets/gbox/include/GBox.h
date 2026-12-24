#pragma once

#include "ActiveObject.h"
#include "Arduino.h"
#include "CommandPacket.h"
#include "Context.h"
#include "Events.h"
#include "LinkMonitor.h"
#include "Log.h"
#include "States.h"

#include <array>
#include <atomic>

#ifndef ARDUINO
extern std::atomic<bool> lowPowerMode;
#endif

constexpr uint8_t BOX_MAX_STATES = static_cast<uint8_t>(StateId::MAX_STATE_ID);
#define MSEC_TO_MIN (60UL * 1000UL)

/* Sleep after ten minutes without activity; tests can override the timeout */
#ifndef GBOX_SLEEP_AFTER_MS
#define GBOX_SLEEP_AFTER_MS (10UL * MSEC_TO_MIN)
#endif

struct SlotReading {
    uint16_t rawValue;
    BoxPieceId piece;
};

struct AdsRouteInfo {
    bool usesI2c3;
    uint8_t address;
    uint8_t channel;
};

using BoxActiveObject = GenericActiveObject<StateId, Event, BOX_MAX_STATES>;
struct CarStatusPacket;
class GBox : public BoxActiveObject {
public:
    /** GBox(): Constructor for the GBox class.
     *  @ctx: Reference to the Context instance containing dependencies.
     */
    GBox(Context &ctx);
    /** Init(): Initialize the GBox state machine.
     *  @initialStateId: The initial state ID to start the state machine.
     */
    void init(StateId initialStateId = StateId::IDLE);

    /** postEvent(): Post an event to the event queue.
     * @evt: The event to be posted.
     * @return 0 on success, -1 on failure.
     */
    int postEvent(Event evt) override;

    /** work(): Process the next event in the event queue.
     *  Delegates to the current state.
     */
    void work() override;

    /** enterLowPowerMode(): Enter low power mode.
     */
    void enterLowPowerMode() override;

    /** debounceAndEnqueue(): Debounce the event and enqueue it if valid.
     * @evt: The event to be debounced and enqueued.
     * @currentTime: The current time in milliseconds.
     */
    void debounceAndEnqueue(Event &evt, unsigned long currentTime);

    /* Bump the inactivity deadline on user actions: button, USB input, a
     * finished scan or program. Radio pings and logs do not count */
    void noteActivity(uint32_t nowMs);

    void initHardware();
    bool runHealthCheck();
#ifndef ARDUINO
    void injectBoardPieces(const BoxBoardPieces &boardPieces);
    void injectRawAdcValues(const std::array<uint16_t, BOX_TOTAL_SLOTS> &rawValues);
#endif

    void restoreFromStop();
    void setSensorRailEnabled(bool enabled);
    void startScanAnimation();
    void updateScanAnimation();
    void stopScanAnimation();
    void runSuccessAnimation();
    void runBuildErrorAnimation();
    void runEmptyBoardAnimation();
    void runRfErrorAnimation();
    void runProgramDoneAnimation();
    /* Scan all slots, then re-check the radio chip; true when every ADS read
     * and the nRF24 check passed, updating systemOk_ to that same result */
    bool scanSlots();
    bool buildProgram(ProgramPacket &packet, bool &isEmpty);
    bool sendProgram(const ProgramPacket &program);

    /* True from the send of a program until the car reports its end */
    bool isProgramRunning() const
    {
        return programRunning_;
    }

    /* Print the box state, then live SPI/radio and I2C ADS probes */
    void printState();

    /* Ask the car for a Status packet and print it; false on timeout */
    bool printCarState();

    /* Send VersionRequest pings until the car answers; false on timeout */
    bool waitCarAwake();
    bool sendClearQueueCommand();
    /* Black out the strip and release both rails before jumping to the ROM
     * bootloader, whose hand-over does not reset the GPIO configuration */
    void prepareForDfu();
    bool isCurrentlyScanning() const;
    void startScanning();
    void interruptScanning();

    static bool routeForSlot(std::size_t slot, AdsRouteInfo &route);

protected:
    virtual void delayMs(int ms) const;

    /* Exercised directly by the host tests, which have no real strip */
    void serviceProgramAnimation();
    void serviceLink();
    void serviceStatus();
    void serviceSleep();
    void showHealthStatus(bool ok);
    const char *pieceToString(BoxPieceId piece) const;

    /* Last health check result, painted on the bottom pixel */
    bool systemOk_;

private:
    void prepareForStop();
    void SystemClock_Config();
    void configurePins();
    void setLedRailEnabled(bool enabled);
    void setSensorRail(bool enabled);
    void printCarStatus(const CarStatusPacket &status);
    void blackoutLeds();
    void runSleepWarningAnimation();
    void runWakeAnimation();

    Context &_ctx;
    LinkMonitor linkMonitor_;
    std::array<SlotReading, BOX_TOTAL_SLOTS> lastScan;
    bool initialized_;
    /* True from the moment the program is acknowledged to the car's
     * ProgramDone notice: the yellow blink runs meanwhile */
    bool programRunning_;
    /* True after the car reports the end, so the green completion frame stays
     * lit as feedback until the next scan or program */
    bool programDone_;
    uint32_t programAnimMs_;
    uint32_t programStartedMs_;
    uint8_t programAnimStep_;
    uint32_t scanAnimStartMs_ = 0;
    uint32_t scanAnimLastStep_ = 0;
    bool scanAnimActive_ = false;
    uint32_t lastVersionSeenMs_;
    uint32_t statusPaintedMs_;
    uint32_t lastActivityMs_;
    unsigned long lastDebounceTime_;
    bool isScanning_;
    static constexpr unsigned long debounceDelay = 50; /* 50ms debounce delay */
};
