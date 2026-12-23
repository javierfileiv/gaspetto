#include "CarSleep.h"

#include "GCar.h"
#include "Log.h"
#include "OtaReceiver.h"
#include "RadioController.h"
#include "pin_definitions.h"

#ifdef ARDUINO
#include <stm32f4xx_hal.h>

namespace
{
RTC_HandleTypeDef car_rtc;

/* Box pings are spaced 1.5 s in LinkMonitor. The car listens around the next
 * expected ping, sleeps the rest of the time and keeps its radio powered down
 * between listen windows. Without a recent ping (Box asleep or an animation),
 * it falls back to search windows so the Box's repeated wake handshake can
 * still find it within five seconds. */
constexpr uint32_t kCarPingPeriodMs = 1500;
constexpr uint32_t kCarGraceMs = 400;
constexpr uint32_t kCarListenWindowMs = 250;
constexpr uint32_t kCarWakeLeadMs = 100;
constexpr uint32_t kCarSyncSleepMs = kCarPingPeriodMs - kCarGraceMs - kCarWakeLeadMs;
/* Search duty cycle: 500 ms listening every 1 s guarantees a phase-shifted
 * 1.5 s ping is caught within two pings without locking to its period */
constexpr uint32_t kCarSearchSleepMs = 500;
constexpr uint32_t kCarSearchListenWindowMs = 500;
constexpr uint8_t kCarSearchMissLimit = 3;
/* Box asleep: slow listen windows still outlast the 200 ms repeated wake
 * handshake sent by the relay when a program or OTA starts */
constexpr uint32_t kCarSlowSleepMs = 2500;
/* LSI is about 32 kHz and the wakeup clock selects RTCCLK / 16 = 2 kHz */
constexpr uint32_t kRtcTicksPerMs = 2;

#ifdef GCAR_SLEEP_TEST_LED
/* Test-only: PC13 stays lit during STOP and goes dark while the car wakes to
 * listen, so the periodic RTC sleep cycles are visible */
constexpr bool kCarSleepTestLed = true;
#else
constexpr bool kCarSleepTestLed = false;
#endif
} /* namespace */

extern "C" void RTC_WKUP_IRQHandler(void)
{
    HAL_RTCEx_WakeUpTimerIRQHandler(&car_rtc);
}
#endif

CarSleep::CarSleep(RadioController &radio, OtaReceiver &ota, EventQueue &events, GCar &car)
        : radio_(radio)
        , ota_(ota)
        , events_(events)
        , car_(car)
{
}

#ifdef ARDUINO
bool CarSleep::rtcBegin()
{
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();

    RCC_OscInitTypeDef osc = {};
    osc.OscillatorType = RCC_OSCILLATORTYPE_LSI;
    osc.PLL.PLLState = RCC_PLL_NONE;
    osc.LSIState = RCC_LSI_ON;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        return false;
    }

    RCC_PeriphCLKInitTypeDef periph = {};
    periph.PeriphClockSelection = RCC_PERIPHCLK_RTC;
    periph.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
        return false;
    }
    __HAL_RCC_RTC_ENABLE();

    car_rtc.Instance = RTC;
    car_rtc.Init.HourFormat = RTC_HOURFORMAT_24;
    car_rtc.Init.AsynchPrediv = 0x7F;
    car_rtc.Init.SynchPrediv = 0xFF;
    car_rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    car_rtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
    car_rtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
    if (HAL_RTC_Init(&car_rtc) != HAL_OK) {
        return false;
    }

    HAL_NVIC_SetPriority(RTC_WKUP_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(RTC_WKUP_IRQn);
    HAL_RTCEx_DeactivateWakeUpTimer(&car_rtc);
    __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&car_rtc, RTC_FLAG_WUTF);
    __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
    return true;
}

bool CarSleep::rtcArm(uint32_t sleepMs)
{
    uint32_t ticks = sleepMs * kRtcTicksPerMs;

    if (ticks == 0) {
        ticks = 1;
    }
    if (ticks > 0xFFFFUL) {
        ticks = 0xFFFFUL;
    }

    HAL_RTCEx_DeactivateWakeUpTimer(&car_rtc);
    __HAL_RTC_WAKEUPTIMER_CLEAR_FLAG(&car_rtc, RTC_FLAG_WUTF);
    __HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
    return HAL_RTCEx_SetWakeUpTimer_IT(&car_rtc, ticks, RTC_WAKEUPCLOCK_RTCCLK_DIV16) == HAL_OK;
}

void CarSleep::sleepOnce(uint32_t sleepMs)
{
    if (!rtcArm(sleepMs)) {
        rtcReady_ = false;
        return;
    }

    if (kCarSleepTestLed) {
        digitalWrite(PIN_LED, LOW);
    }
    HAL_SuspendTick();
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    SystemClock_Config();
    HAL_ResumeTick();
    if (kCarSleepTestLed) {
        digitalWrite(PIN_LED, HIGH);
    }
}

/* Returns true when application traffic arrived and the main loop must run.
 * A VersionRequest extends the grace window so a following Program, OTA Begin
 * or clear-queue packet lands while the car is still listening. */
bool CarSleep::listenWindow(uint32_t windowMs, bool &heardPing)
{
    uint32_t lastRequest = radio_.lastVersionRequestMs();
    const uint32_t started = millis();
    uint32_t end = started + windowMs;

    heardPing = false;
    while (true) {
        radio_.processRadio();
        ota_.service();
        if (!events_.IsEmpty() || ota_.isActive()) {
            return true;
        }

        const uint32_t request = radio_.lastVersionRequestMs();
        const uint32_t now = millis();
        if (request != lastRequest) {
            lastRequest = request;
            heardPing = true;
            end = now + kCarGraceMs;
        }
        if (static_cast<int32_t>(now - end) >= 0) {
            return false;
        }
        delay(1);
    }
}

void CarSleep::service()
{
    const uint32_t now = millis();
    if (!activityStarted_) {
        activityStarted_ = true;
        lastActivityMs_ = now;
    }
    if (ota_.isActive()) {
        /* The relay is sending 28-byte packets every few milliseconds: radio
         * log transmissions would stop listening mid-burst and fill the RX
         * FIFO. Keep OTA logs on Serial until the transfer ends */
        gaspetto_log::setMuted(true);
        lastActivityMs_ = now;
        missedPings_ = 0;
        return;
    }
    if (car_.getCurrentStateId() != StateId::IDLE || !events_.IsEmpty()) {
        gaspetto_log::setMuted(false);
        lastActivityMs_ = now;
        missedPings_ = 0;
        return;
    }
    if ((now - lastActivityMs_) < GCAR_SLEEP_AFTER_MS) {
        gaspetto_log::setMuted(false);
        return;
    }

    if (!rtcTried_) {
        rtcTried_ = true;
        rtcReady_ = rtcBegin();
    }
    if (!rtcReady_) {
        gaspetto_log::setMuted(false);
        return;
    }

    /* Sleeping leaves no main-loop service time for the radio log queue;
     * hand queued lines to Serial instead, or the backlog would flood the
     * first data packets of an OTA/program that wakes the car */
    LOGLN(F("GCar: going to sleep"));
    gaspetto_log::flushPending();
    gaspetto_log::setMuted(true);

    uint32_t nextSleepMs = kCarSearchSleepMs;
    uint32_t nextListenMs = kCarSearchListenWindowMs;
    const uint32_t lastRequest = radio_.lastVersionRequestMs();
    if (lastRequest != 0 && (now - lastRequest) < kCarPingPeriodMs) {
        const uint32_t elapsed = now - lastRequest;
        const uint32_t target = kCarPingPeriodMs - kCarWakeLeadMs;
        nextSleepMs = elapsed < target ? target - elapsed : 1;
        nextListenMs = kCarListenWindowMs;
    }

    while (car_.getCurrentStateId() == StateId::IDLE && events_.IsEmpty() && !ota_.isActive()) {
        radio_.powerDown();
        sleepOnce(nextSleepMs);
        if (!rtcReady_) {
            radio_.powerUp();
            gaspetto_log::setMuted(false);
            return;
        }
        radio_.powerUp();

        bool heardPing = false;
        if (listenWindow(nextListenMs, heardPing)) {
            gaspetto_log::setMuted(false);
            missedPings_ = 0;
            lastActivityMs_ = millis();
            return;
        }

        if (heardPing) {
            missedPings_ = 0;
            nextSleepMs = kCarSyncSleepMs;
            nextListenMs = kCarListenWindowMs;
        } else {
            if (missedPings_ < 255U) {
                ++missedPings_;
            }
            if (missedPings_ < kCarSearchMissLimit) {
                nextSleepMs = kCarSearchSleepMs;
                nextListenMs = kCarSearchListenWindowMs;
            } else {
                nextSleepMs = kCarSlowSleepMs;
                nextListenMs = kCarListenWindowMs;
            }
        }
    }
}
#else
void CarSleep::service()
{
}
#endif
