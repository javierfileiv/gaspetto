#include "RadioController.h"

#include "Arduino.h"
#include "Events.h"
#include "FirmwareVersion.h"
#include "RadioProtocol.h"
#include "config_radio.h"
#include "radio_send.h"

#include <cstring>

const uint64_t address = 0xdeadbeef11LL;
float payload = 0.0;

#if defined(NRF_IRQ_PIN)
/* Written by the pin interrupt and read by processRadio(): the count is one
 * per IRQ assertion, not one per packet, because the line stays low until
 * RX_DR is cleared, so a burst already sitting in the FIFO produces a single
 * falling edge */
volatile uint32_t irq_edge_count = 0;
volatile uint32_t irq_last_edge_ms = 0;

/* Free function, not a method: attachInterrupt() takes a plain function
 * pointer. It only records, because starting an SPI transfer inside an
 * interrupt would stall the bus the main loop is also using */
void radio_controller_count_irq_edge()
{
    ++irq_edge_count;
    irq_last_edge_ms = millis();
}
#endif

RadioController::RadioController(RF24 &radio, EventQueue *gaspettoQueue,
                                 const uint8_t writing_addr[5], const uint8_t reading_addr[5],
                                 PriorityEventQueue *priorityQueue)
        : gaspettoQueue(gaspettoQueue)
        , priorityGaspettoQueue(priorityQueue)
        , _radio(radio)
{
    for (int i = 0; i < 5; i++) {
        this->writing_addr[i] = writing_addr[i];
        this->reading_addr[i] = reading_addr[i];
    }
    logLineLen = 0;
    std::memset(logLine, 0, sizeof(logLine));
}

void RadioController::init()
{
    LOG(F("Writing address: "));
    for (int i = 0; i < 5; i++) {
        LOG(writing_addr[i], HEX);
        LOG(F(" "));
    }
    LOGLN();
    LOG(F("Reading address: "));
    for (int i = 0; i < 5; i++) {
        LOG(reading_addr[i], HEX);
        LOG(F(" "));
    }
    LOGLN();
    if (!_radio.begin()) {
        radioUnavailable = true;
        LOGLN(F("radio hardware is not responding!!"));
        return;
    }
    radioUnavailable = false;
#ifdef ARDUINO
    /* A module can come back from a test with the continuous-carrier bits set,
     * and it keeps RF_SETUP across MCU resets because its supply never drops.
     * In that mode the chip answers SPI and transmits a carrier instead of
     * packets, so the link is silent with no other symptom: leave the mode
     * explicitly before trusting the radio */
    _radio.stopConstCarrier();
#endif
    _radio.setPALevel(PA_LEVEL);
    _radio.setDataRate(DATA_RATE);
    _radio.setAddressWidth(5);
    /* Three retransmissions instead of the library's fifteen: a packet the
     * other side never acknowledges must not cost 22 ms, and the bounded send
     * in sendBuffer needs MAX_RT to arrive well inside its timeout */
    _radio.setRetries(2, 3);
    /* Support both EventPacket (2 bytes) and CommandPacket (32 bytes). */
    _radio.setPayloadSize(sizeof(CommandPacket));
    _radio.openWritingPipe(writing_addr);
    _radio.openReadingPipe(1, reading_addr);
    _radio.printDetails();
    _radio.printPrettyDetails();
#if defined(NRF_IRQ_PIN)
    /* Attach before startListening(): a packet landing in between would have
     * no interrupt to announce it. The pull-up is set first because
     * attachInterrupt() keeps the pull it finds, and it holds an unwired pin
     * high instead of letting it float into phantom edges */
    irq_edge_count = 0;
    irq_last_edge_ms = 0;
    pinMode(NRF_IRQ_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(NRF_IRQ_PIN), radio_controller_count_irq_edge, FALLING);
    _radio.clearStatusFlags();
    /* Only RX_DR reaches the pin: with TX_DS unmasked, every log line this
     * device sends would count as a received packet */
    _radio.setStatusFlags(RF24_RX_DR);
#endif
    _radio.powerUp();
    _radio.startListening();
#ifdef GASPETTO_LOG_OVER_NRF24
    /* The chip answered begin(), so fragments can be framed and sent from
     * here on: until this point the log output mirrored onto the console */
    Log::markNrf24Ready();
#endif
}

void RadioController::processRadio()
{
    uint8_t buffer[sizeof(CommandPacket)];
    uint8_t pipe;

    /* Quiet: the chip is out of RX mode and nothing must be read from it. A
     * radio that failed begin() must not be polled either: a dead SPI bus
     * reads FIFO_STATUS as zero and would look like an endless packet stream */
    if (radioQuiet || radioUnavailable) {
        return;
    }

    /* RX processing. */
    if (_radio.available(&pipe)) {
        _radio.read(buffer, sizeof(buffer)); /* Fetch payload from FIFO. */

        /* The pipe is not printed: the packet's own line below says what
         * arrived, and a periodic answer such as the link ping printed one
         * bare "pipe 1" per second with nothing to explain it */

        /* Byte 0 names the packet: a program keeps its command count
         * there (never above 31) and every other kind carries a
         * PacketTag, so one switch routes them all. The old heuristic
         * read byte 1, which is a CommandId on a program and on an
         * event alike: an event carrying a low CommandId was decoded as
         * a program. */
        switch (static_cast<PacketTag>(buffer[0])) {
        case PacketTag::Event: {
            EventPacket eventPacket;
            std::memcpy(&eventPacket, buffer, sizeof(eventPacket));
            LOG(F("Radio RX: EventPacket "));
            LOG(eventIdToString(static_cast<EventId>(eventPacket.eventId)));
            LOG(F(" "));
            LOG(commandIdToString(static_cast<CommandId>(eventPacket.payload)));
            LOGLN(F("."));

            /* A diagnostic, not an application event: the car reports what its
             * IRQ pin saw and the state machine never hears about it. The
             * packet causing this report landed a moment ago, so a wired pin
             * has already counted at least one falling edge */
            if (static_cast<EventId>(eventPacket.eventId) == EventId::IRQ_TEST) {
#if defined(NRF_IRQ_PIN)
                LOG(F("[irq] A4 falling edges="));
                LOG(static_cast<int>(irq_edge_count));
                LOG(F(", last at "));
                LOG(static_cast<int>(irq_last_edge_ms));
                LOGLN(F(" ms"));
#else
                LOGLN(F("[irq] no IRQ pin on this target"));
#endif
                break;
            }

            /* Post to active object queue. */
            Event evt = Event::fromPacket(eventPacket);
            enqueueApplicationEvent(evt);
            break;
        }
        case PacketTag::Telemetry: {
            TelemetryPacket telemetry;
            std::memcpy(&telemetry, buffer, sizeof(telemetry));
            /* Watched, not acted on: the command that hands telemetry to
             * the application is still to be written */
            LOG(F("Radio RX: Telemetry yaw="));
            LOG(telemetry.yaw, 1);
            LOG(F(" tgt="));
            LOG(telemetry.targetYaw, 1);
            LOG(F(" state="));
            LOGLN(static_cast<int>(telemetry.state));
            break;
        }
        case PacketTag::Log:
            handleLogFragment(buffer);
            break;
        case PacketTag::VersionRequest:
            versionRequestLastMs = millis();
            respondVersion();
            break;
        case PacketTag::Version: {
            VersionPacket version;
            std::memcpy(&version, buffer, sizeof(version));
            versionLastMs = millis();
            versionBusy = version.busy != 0;

            /* A box pings once a second: printing the same identity every time
             * would flood the console, so only a new one, or an answer the
             * operator asked for, gets a line */
            const bool sameIdentity =
                    version.build == versionBuild && version.wire == versionWire &&
                    std::strncmp(version.version, versionHash, sizeof(versionHash)) == 0;

            if (versionLogForced || !sameIdentity) {
                versionBuild = version.build;
                versionWire = version.wire;
                std::strncpy(versionHash, version.version, sizeof(versionHash) - 1);
                versionHash[sizeof(versionHash) - 1] = '\0';
                versionLogForced = false;

                LOG(F("Radio RX: version build "));
                LOG(static_cast<int>(version.build));
                LOG(F(" ("));
                LOG(version.version);
                LOG(F("), wire protocol v"));
                LOGLN(static_cast<int>(version.wire));
            }
            break;
        }
        case PacketTag::StatusRequest:
            respondStatus();
            break;
        case PacketTag::Status: {
            std::memcpy(&peerStatus, buffer, sizeof(peerStatus));
            ++carStatusSeq;
            break;
        }
        case PacketTag::Program: {
            /* The main sequence and the loop zone it replays: the car turns
             * each marker into the loop commands, so the wire never carries
             * the same run more than once */
            ProgramPacket program;
            std::memcpy(&program, buffer, sizeof(program));
            decodeProgram(program);
            break;
        }
        case PacketTag::ProgramDone:
            /* The car finished the batch it was given: let the application
             * animate it, it knows what a finished program means */
            LOGLN(F("Radio RX: program done"));
            if (programDoneHandler != nullptr) {
                programDoneHandler();
            }
            break;
        case PacketTag::Ota: {
            OtaPacket packet;
            std::memcpy(&packet, buffer, sizeof(packet));
            if (otaHandler != nullptr) {
                otaHandler(packet);
            } else if (!otaWarningShown) {
                /* One line is enough: a full transfer is thousands of packets
                 * and a log per packet would flood the radio it is using */
                otaWarningShown = true;
                LOGLN(F("Radio RX: OTA packet with no receiver, dropped."));
            }
            break;
        }
        default:
            /* Not a tag: byte 0 is the command count of a program, and a
             * count above the maximum means an unknown tag after all */
            if (buffer[0] > BOX_MAX_PAYLOAD_COMMANDS) {
                LOGLN(F("Radio RX: unknown packet tag, dropped."));
                break;
            }
            CommandPacket *boxPacket = reinterpret_cast<CommandPacket *>(buffer);
            LOG(F("Radio RX: CommandPacket count="));
            LOGLN(static_cast<int>(boxPacket->count));
            decodeCommandPacket(*boxPacket);
            break;
        }
    }
    /* TX processing. Only send the first one. */
    if (!radioQueue.IsEmpty()) {
        EventPacket packet;
        Event evt;

        radioQueue.dequeue(evt);
        LOG(F("RadioController::ProcessRadio: "));
        LOG(eventIdToString(evt.getEventId()));
        LOG(F(" - "));
        LOGLN(commandIdToString(evt.getPayload()));
        evt.toPacket(packet);
        packet.tag = static_cast<uint8_t>(PacketTag::Event);
        /* Same bounded path as every other send: the caller reports whether
         * the other side acknowledged, and a dead chip cannot hold the loop */
        sendBuffer(&packet, sizeof(packet));
        LOG(F("RadioController::ProcessRadio: Sent EventId:"));
        LOG(eventIdToString(static_cast<EventId>(packet.eventId)));
        LOG(F(" CommandId:"));
        LOG(commandIdToString(static_cast<CommandId>(packet.payload)));
        LOGLN(F("."));
    }
}

void RadioController::respondVersion()
{
    VersionPacket packet = {};

    packet.tag = static_cast<uint8_t>(PacketTag::Version);
    packet.wire = kWireProtocolVersion;
    packet.build = static_cast<uint16_t>(FW_VERSION);
    /* A non-empty queue is a program the car has not finished: the box uses
     * this to keep a long yellow blink alive without guessing its duration */
    const bool appBusy = (gaspettoQueue != nullptr && !gaspettoQueue->IsEmpty()) ||
                         (priorityGaspettoQueue != nullptr && !priorityGaspettoQueue->IsEmpty());
    packet.busy = appBusy ? 1U : 0U;
    /* The revision is a short hash, "-dirty" included when the tree was not
     * clean at build time. The field starts zeroed, so an over-long string is
     * truncated instead of left unterminated */
    std::strncpy(packet.version, FW_BUILD, sizeof(packet.version) - 1);

    sendBuffer(&packet, sizeof(packet));
}

void RadioController::respondStatus()
{
    if (statusProvider == nullptr) {
        return;
    }
    CarStatusPacket packet = {};
    statusProvider(packet);
    packet.tag = static_cast<uint8_t>(PacketTag::Status);
    sendBuffer(&packet, sizeof(packet));
}

void RadioController::sendEvent(Event evt)
{
    if (radioQueue.IsFull()) {
        LOGLN(F("RadioController::SendEvent: Queue is full."));
        return;
    }
    radioQueue.enqueue(evt);
}

EventQueue *RadioController::getRadioQueue()
{
    return &radioQueue;
}

bool RadioController::sendBuffer(const void *data, uint8_t len)
{
    /* RF24's write() returns as soon as the payload is loaded, so it reports
     * success before the acknowledgement can be known. This bounded pair
     * waits for TX_DS or MAX_RT, which makes the verdict real, and gives up
     * after the timeout so a chip that never answers cannot hold the loop.
     *
     * startWrite()'s return value is ignored on purpose: it reports bit 0 of
     * the STATUS register, which is RX_DR, not the TX FIFO's full flag, so a
     * telemetry packet waiting in the RX FIFO made it look like a failed load
     * and the send was reported refused while the car had answered */
    constexpr uint32_t TX_TIMEOUT_MS = 10;

    /* Quiet: a program or a log must not go out while the radio is handed to
     * another link. Refusing here also keeps the chip from loading a payload
     * it cannot transmit. An unavailable radio cannot take a payload at all */
    if (radioUnavailable) {
        return false;
    }
    if (radioQuiet) {
        LOGLN(F("RadioController: radio is idle, send refused"));
        return false;
    }

    return radio_send(_radio, data, len, TX_TIMEOUT_MS);
}

bool RadioController::isChipConnected()
{
    if (radioUnavailable) {
        return false;
    }
    return _radio.isChipConnected();
}

void RadioController::powerDown()
{
#ifdef ARDUINO
    if (!radioUnavailable) {
        _radio.powerDown();
    }
#endif
}

void RadioController::powerUp()
{
#ifdef ARDUINO
    if (radioUnavailable) {
        return;
    }
    _radio.powerUp();
    delay(5);
    _radio.startListening();
#endif
}

void RadioController::setOtaHandler(OtaHandler handler)
{
    otaHandler = handler;
    otaWarningShown = false;
}

void RadioController::setProgramDoneHandler(ProgramDoneHandler handler)
{
    programDoneHandler = handler;
}

void RadioController::setStatusProvider(StatusProvider provider)
{
    statusProvider = provider;
}

void RadioController::setLogPeerPrefix(const char *prefix)
{
    logPeerPrefix = prefix;
}

uint32_t RadioController::irqEdgeCount() const
{
#if defined(NRF_IRQ_PIN)
    return irq_edge_count;
#else
    return 0;
#endif
}

uint32_t RadioController::irqLastEdgeMs() const
{
#if defined(NRF_IRQ_PIN)
    return irq_last_edge_ms;
#else
    return 0;
#endif
}

void RadioController::setQuiet(bool quiet)
{
    if (quiet == radioQuiet) {
        return;
    }
    radioQuiet = quiet;

    if (radioUnavailable) {
        return;
    }

    /* RX is where the chip answers a packet with its acknowledge: leaving that
     * mode is what makes it silent, and sendBuffer() refuses the other
     * direction while the flag is set */
    if (radioQuiet) {
        _radio.stopListening();
    } else {
        _radio.startListening();
    }
}

bool RadioController::sendTelemetry(const TelemetryPacket &telemetry)
{
    /* One address for everything this device sends: sendBuffer() switches
     * no pipe, so the telemetry rides writing_addr (_box_ for the car) like
     * an event does, and the auto-ack comes back on pipe 0 as always. The
     * tag is stamped here so no caller has to know the wire format. */
    TelemetryPacket packet = telemetry;
    packet.tag = static_cast<uint8_t>(PacketTag::Telemetry);

    return sendBuffer(&packet, sizeof(packet));
}

void RadioController::decodeCommandPacket(const CommandPacket &packet)
{
    LOG(F("Radio RX: decode command count="));
    LOG(static_cast<int>(packet.count));
    LOGLN();

    if (packet.count == 0 || packet.count > BOX_MAX_PAYLOAD_COMMANDS) {
        if (packet.count != 0) {
            LOGLN(F("Invalid count in CommandPacket"));
        }
        return;
    }

    /* The box uses this packet to stop a run and wipe what is left of it. The
     * clear has to happen before the enqueue: otherwise the stop would land
     * behind the partial program the car still has queued, and the car would
     * drive that program to its end first. One pass over at most 31 bytes
     * makes the pair immediate */
    if (gaspettoQueue != nullptr) {
        for (uint8_t i = 0; i < packet.count; ++i) {
            if (static_cast<CommandId>(packet.commands[i]) == CommandId::QUEUE_CLEAR) {
                gaspettoQueue->clear();
                LOGLN(F("Radio RX: queue cleared before the stop"));
                break;
            }
        }
    }

    enqueueCommands(packet.commands, packet.count);
}

void RadioController::decodeProgram(const ProgramPacket &packet)
{
    if (packet.mainCount == 0 || packet.mainCount > BOX_MAIN_SLOTS ||
        packet.loopCount > BOX_LOOP_SLOTS) {
        LOGLN(F("Radio RX: invalid program, dropped."));
        return;
    }

    LOG(F("Radio RX: program main="));
    LOG(static_cast<int>(packet.mainCount));
    LOG(F(" loop="));
    LOGLN(static_cast<int>(packet.loopCount));

    for (uint8_t i = 0; i < packet.mainCount; ++i) {
        const bool queued = (static_cast<CommandId>(packet.main[i]) == CommandId::LOOP_CALL) ?
                                    enqueueCommands(packet.loop, packet.loopCount) :
                                    enqueueCommand(packet.main[i]);

        /* The queue is full: the rest of the program cannot run, so stop
         * instead of repeating the same refusal for every remaining piece */
        if (!queued) {
            return;
        }
    }
}

bool RadioController::enqueueCommand(uint8_t rawCommand)
{
    CommandId cmdId = static_cast<CommandId>(rawCommand);
    LOG(F("Radio RX: command "));
    LOG(commandIdToString(cmdId));

    /* A marker or a padding byte is not an action: the program decoder has
     * already replaced every LOOP_CALL with the loop zone */
    if (cmdId == CommandId::NONE || cmdId == CommandId::LOOP_CALL) {
        LOGLN();
        return true;
    }

    Event evt(EventId::ACTION, cmdId);
    return enqueueApplicationEvent(evt);
}

bool RadioController::enqueueApplicationEvent(Event evt)
{
    if (eventTakesPriority(evt) && priorityGaspettoQueue != nullptr) {
        if (priorityGaspettoQueue->IsFull()) {
            LOGLN(F("Radio RX: priority queue full."));
            return false;
        }
        priorityGaspettoQueue->enqueue(evt);
        LOG(F(" queued urgent; priority queue size="));
        LOGLN(static_cast<int>(priorityGaspettoQueue->GetSize()));
        return true;
    }

    if (gaspettoQueue == nullptr) {
        LOGLN(F("Radio RX: app queue unavailable."));
        return false;
    }
    if (gaspettoQueue->IsFull()) {
        LOGLN(F("Radio RX: app queue full."));
        return false;
    }
    gaspettoQueue->enqueue(evt);
    LOG(F(" queued; app queue size="));
    LOGLN(static_cast<int>(gaspettoQueue->GetSize()));
    return true;
}

bool RadioController::enqueueCommands(const uint8_t *commands, uint8_t count)
{
    for (uint8_t i = 0; i < count; ++i) {
        if (!enqueueCommand(commands[i])) {
            return false;
        }
    }

    return true;
}

void RadioController::handleLogFragment(const uint8_t *buffer)
{
    const uint8_t flags = buffer[1];
    const uint8_t dataLen = flags & 0x7FU;
    const bool hasMore = (flags & 0x80U) != 0U;
    const uint8_t room = static_cast<uint8_t>(sizeof(logLine) - logLineLen);
    const uint8_t copy = (dataLen < room) ? dataLen : room;

    if (copy < dataLen) {
        LOGLN(F("Radio RX: log line too long, truncated."));
    }

    std::memcpy(&logLine[logLineLen], &buffer[2], copy);
    logLineLen = static_cast<uint8_t>(logLineLen + copy);

    if (hasMore) {
        return;
    }

    /* Name the sender once the line is complete: the receiver's own log
     * lines have no prefix, and the two must not be confused in one stream */
    if (logPeerPrefix != nullptr) {
        LOG(logPeerPrefix);
    }

    for (uint8_t i = 0; i < logLineLen; ++i) {
        LOG(static_cast<char>(logLine[i]));
    }
    LOGLN();
    logLineLen = 0;
}
