#pragma once

#include "Arduino.h"
#include "CommandPacket.h"
#include "EventQueue.h"
#include "Events.h"
#include "Log.h"
#include "OtaProtocol.h"
#include "RadioProtocol.h"

#include <stdint.h>

/** @brief Application-specific event queue type for RadioController. */
using EventQueue = GenericEventQueue<Event>;

/* Enum for radio-specific events. */
enum class RadioEventId : uint8_t { RADIO_RX, RADIO_TX };

class RF24;

class RadioController : public Log {
public:
    using OtaHandler = void (*)(const OtaPacket &packet);
    using ProgramDoneHandler = void (*)(void);
    /* Fill the payload fields of a Status answer; the radio stamps the tag */
    using StatusProvider = void (*)(CarStatusPacket &packet);

    RadioController(RF24 &radio, EventQueue *gaspettoQueue, const uint8_t writing_addr[5],
                    const uint8_t reading_addr[5], PriorityEventQueue *priorityQueue = nullptr);
    void init();
    void processRadio();
    void sendEvent(Event evt);
    EventQueue *getRadioQueue();
    bool sendBuffer(const void *data, uint8_t len);
    bool isChipConnected();
    /* Put the nRF24 to power-down before STOP and bring it back to RX after
     * wake, keeping its configuration untouched */
    void powerDown();
    void powerUp();

    /** setOtaHandler(): Install the receiver of an image transfer
     * @handler: called for every OTA packet; null drops them
     */
    void setOtaHandler(OtaHandler handler);

    /** setProgramDoneHandler(): Install the receiver of the car's end of
     * program notice; null ignores it */
    void setProgramDoneHandler(ProgramDoneHandler handler);

    /** setStatusProvider(): Install the builder that answers a StatusRequest
     * with this device's state; null ignores the request */
    void setStatusProvider(StatusProvider provider);

    /** carStatusSequence(): increments on every received Status packet, so a
     * requester can wait for a fresh answer instead of an old cached one */
    uint32_t carStatusSequence() const
    {
        return carStatusSeq;
    }

    /** carStatus(): the last car status answer received; only valid once
     * carStatusSequence() is non-zero */
    const CarStatusPacket &carStatus() const
    {
        return peerStatus;
    }

    /** setLogPeerPrefix(): Name the device whose log lines arrive on the
     * radio, so they can be told apart from this device's own lines */
    void setLogPeerPrefix(const char *prefix);

    /** lastVersionMs(): when the last Version answer arrived, 0 if none yet;
     * a box uses its age as the witness that the other side is alive */
    uint32_t lastVersionMs() const
    {
        return versionLastMs;
    }

    /** lastVersionRequestMs(): when the last VersionRequest arrived; a
     * periodically sleeping car uses it to arm the next listen window */
    uint32_t lastVersionRequestMs() const
    {
        return versionRequestLastMs;
    }

    /** peerBusy(): the last Version answer said the other side still has a
     * program to run, so a box can keep its animation honest without
     * guessing how long the program will take */
    bool peerBusy() const
    {
        return versionBusy;
    }

    /** requestVersionLog(): print the next Version answer even when it is the
     * build the periodic ping already showed */
    void requestVersionLog()
    {
        versionLogForced = true;
    }

    /** setQuiet(): Leave RX mode and refuse every send, so this device does
     * not disturb another link on the bench; false listens again */
    void setQuiet(bool quiet);

    /** printLogFragment(): reassemble one fragment received while the OTA
     * relay owns the radio; the pipe is not needed by the box */
    void printLogFragment(uint8_t pipe, const uint8_t *payload)
    {
        (void)pipe;
        handleLogFragment(payload);
    }

    /** irqEdgeCount(): falling edges seen on the module's IRQ line since
     * init, 0 when the target has no IRQ pin wired */
    uint32_t irqEdgeCount() const;

    /** irqLastEdgeMs(): millis() of the last falling edge, 0 when none */
    uint32_t irqLastEdgeMs() const;

    bool isQuiet() const
    {
        return radioQuiet;
    }

    /**
     * sendTelemetry(): Send telemetry packet via radio
     * @param telemetry: The telemetry data to send
     * @return true if successfully sent, false otherwise
     */
    bool sendTelemetry(const TelemetryPacket &telemetry);

private:
    /**
     * @brief Decode a CommandPacket and enqueue each command as EVENT_ACTION.
     * @param packet The CommandPacket to decode.
     */
    void decodeCommandPacket(const CommandPacket &packet);

    /* Expand a program into the car's command queue: every loop marker is
     * replaced by the loop zone it carries */
    void decodeProgram(const ProgramPacket &packet);

    /* Enqueue one raw command byte; false when the queue cannot take it */
    bool enqueueCommand(uint8_t rawCommand);

    /* Enqueue a run of raw command bytes, skipping the no-op ones; false as
     * soon as the queue cannot take another one */
    bool enqueueCommands(const uint8_t *commands, uint8_t count);

    /* Route one event to the priority queue or the normal application queue */
    bool enqueueApplicationEvent(Event evt);

    /* Reassemble one received log fragment and print the line once the
     * final piece arrives */
    void handleLogFragment(const uint8_t *buffer);

    /* Answer a VersionRequest with this build's identity */
    void respondVersion();

    /* Answer a StatusRequest with the installed provider, when any */
    void respondStatus();

    RF24 &_radio;
    uint8_t writing_addr[5];
    uint8_t reading_addr[5];
    EventQueue radioQueue;
    EventQueue *gaspettoQueue;
    PriorityEventQueue *priorityGaspettoQueue;
    OtaHandler otaHandler = nullptr;
    ProgramDoneHandler programDoneHandler = nullptr;
    StatusProvider statusProvider = nullptr;
    const char *logPeerPrefix = nullptr;
    CarStatusPacket peerStatus = {};
    uint32_t carStatusSeq = 0;
    bool otaWarningShown = false;
    bool radioQuiet = false;
    bool radioUnavailable = false;
    uint8_t logLine[64];
    uint8_t logLineLen;
    uint32_t versionLastMs = 0;
    uint32_t versionRequestLastMs = 0;
    uint16_t versionBuild = 0;
    uint8_t versionWire = 0;
    bool versionBusy = false;
    char versionHash[28] = "";
    bool versionLogForced = false;
};
