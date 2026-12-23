#pragma once

#include "Arduino.h"
#include "Context.h"

#include <cstdint>

class GCar;
class OtaReceiver;
class RadioController;

#define MSEC_TO_MIN (60UL * 1000UL)

/* Stay awake this long after the last program/activity before entering STOP;
 * tests and bench runs can override the timeout with a build define */
#ifndef GCAR_SLEEP_AFTER_MS
#define GCAR_SLEEP_AFTER_MS (4UL * MSEC_TO_MIN)
#endif

/* Periodic STOP sleep for the car: the RTC wakes it to listen for the Box's
 * pings, the application traffic keeps it awake, and the radio is powered
 * down between windows */
class CarSleep {
public:
    CarSleep(RadioController &radio, OtaReceiver &ota, EventQueue &events, GCar &car);

    /* Sleep when the car is idle, or return immediately when a command, OTA
     * or program needs the main loop */
    void service();

private:
#ifdef ARDUINO
    bool rtcBegin();
    bool rtcArm(uint32_t sleepMs);
    void sleepOnce(uint32_t sleepMs);
    bool listenWindow(uint32_t windowMs, bool &heardPing);

    bool rtcReady_ = false;
    bool rtcTried_ = false;
    bool activityStarted_ = false;
    uint8_t missedPings_ = 0;
    uint32_t lastActivityMs_ = 0;
#endif

    RadioController &radio_;
    OtaReceiver &ota_;
    EventQueue &events_;
    GCar &car_;
};
