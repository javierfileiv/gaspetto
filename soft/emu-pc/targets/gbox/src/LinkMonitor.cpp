#include "LinkMonitor.h"

bool LinkMonitor::service(uint32_t nowMs)
{
    const uint32_t sinceService = nowMs - _lastServiceMs;

    _lastServiceMs = nowMs;

    /* A blocking animation keeps the loop away for seconds: that is not the
     * link going quiet. Give the window a fresh start, and let the ping that
     * is now due decide whether the car is still there */
    if (sinceService > kBlockedGapMs && _state == State::Alive) {
        _lastAnswerMs = nowMs;
    }

    /* Unsigned subtraction: the clock wrapping after forty-nine days must not
     * freeze the state. Only a link that was alive becomes lost once the
     * answer window expires: unknown stays unknown until the first answer so
     * a late boot answer never flashes red */
    if ((_state == State::Alive) && ((nowMs - _lastAnswerMs) >= kAliveWindowMs)) {
        _state = State::Lost;
        _awaitingAnswer = false;
    }

    /* One ping per period. The clock starts at zero, so the first one leaves
     * after a second; the boot health check already takes longer than that,
     * which is why the first loop pings at once on the real box */
    if ((nowMs - _lastPingMs) >= kPingPeriodMs) {
        _lastPingMs = nowMs;
        _awaitingAnswer = (_state == State::Alive);
        return true;
    }

    /* An unanswered alive ping is retried quickly so a sleeping car's short
     * listen window catches the burst before the alive window expires. The
     * retry updates _lastPingMs, so once the car answers the next normal ping
     * stays aligned with the car's sync sleep schedule */
    if ((_state == State::Alive) && _awaitingAnswer && ((nowMs - _lastPingMs) >= kRetryPingMs)) {
        _lastPingMs = nowMs;
        return true;
    }

    return false;
}

void LinkMonitor::noteAnswer(uint32_t nowMs)
{
    _lastAnswerMs = nowMs;
    _state = State::Alive;
    _awaitingAnswer = false;
}
