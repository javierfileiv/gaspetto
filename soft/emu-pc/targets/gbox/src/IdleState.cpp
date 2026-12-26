#include "IdleState.h"

#include "GBox.h"

void IdleState::enter()
{
    /* Sleep is scheduled by GBox::serviceSleep after the inactivity timeout:
     * entering IDLE must not stop the box while the USB shell or the status
     * panel is still meant to stay alive */
}

void IdleState::processEvent(Event &evt)
{
    GBox *box = static_cast<GBox *>(active_object_);

    switch (evt.getEventId()) {
    case EventId::BUTTON_PRESSED:
        box->transitionTo(StateId::PROCESSING);
        break;
    default:
        break;
    }
}
