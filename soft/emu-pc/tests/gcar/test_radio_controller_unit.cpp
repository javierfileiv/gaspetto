#include "CommandPacket.h"
#include "Events.h"
#include "FirmwareVersion.h"
#include "RadioController.h"
#include "RadioProtocol.h"
#include "States.h"
#include "config_radio.h"
#include "mock_Arduino.h"
#include "mock_RF24.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

using ::testing::_;
using ::testing::DoAll;
using ::testing::InSequence;
using ::testing::Invoke;
using ::testing::NiceMock;
using ::testing::Return;
using ::testing::StrictMock;

namespace
{
/* Both queues take their capacity from config_event.h: hardcoding 10 here
 * broke as soon as QUEUE_SIZE grew to hold a whole program */
constexpr uint8_t kQueueCapacity = QUEUE_SIZE;

bool same5(const uint8_t *lhs, const uint8_t *rhs)
{
    return std::memcmp(lhs, rhs, 5) == 0;
}

class RadioControllerUnitTest : public ::testing::Test {
protected:
    EventQueue appQueue;
    /* The version answer stamps millis(): the emulated Arduino routes it
     * through this singleton, which has to exist for the stamp to work */
    NiceMock<MockArduino> arduino;
    StrictMock<MockRF24> rf{ 10000000 };
    RadioController controller{ rf, &appQueue, gbox_pipe_name, gcar_pipe_name };

    static Event makeAction(CommandId cmd)
    {
        return Event{ EventId::ACTION, cmd };
    }

    void fillRadioQueue()
    {
        for (uint8_t i = 0; i < kQueueCapacity; ++i) {
            controller.sendEvent(makeAction(CommandId::MOTOR_FORWARD));
        }
        ASSERT_TRUE(controller.getRadioQueue()->IsFull());
    }

    void fillAppQueue()
    {
        for (uint8_t i = 0; i < kQueueCapacity; ++i) {
            Event evt = makeAction(CommandId::MOTOR_FORWARD);
            ASSERT_TRUE(appQueue.enqueue(evt));
        }
        ASSERT_TRUE(appQueue.IsFull());
    }
};

void fillTestStatus(CarStatusPacket &packet)
{
    packet.state = 1;
    packet.movement = 4;
    packet.speed = 34;
    packet.trim = -5;
    packet.mainQueue = 2;
    packet.priorityQueue = 1;
}
}

TEST_F(RadioControllerUnitTest, IrqTestEventIsReportedAndNeverQueued)
{
    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::IRQ_TEST);
    packet.payload = static_cast<uint8_t>(CommandId::NONE);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                std::memset(buf, 0, len);
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    /* A diagnostic for the operator, not something the state machine acts on */
    EXPECT_NE(out.find("[irq]"), std::string::npos);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, IrqCountersReadWithoutAnIrqPin)
{
    /* The host build has no IRQ pin wired: both getters answer a plain zero
     * instead of leaking whatever the target happened to count */
    EXPECT_EQ(controller.irqEdgeCount(), 0U);
    EXPECT_EQ(controller.irqLastEdgeMs(), 0U);
}

TEST_F(RadioControllerUnitTest, ProcessRadioTransmitsQueuedEvent)
{
    Event evt = makeAction(CommandId::MOTOR_TURN_LEFT);
    controller.sendEvent(evt);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(false));
    EXPECT_CALL(rf, _stopListening());
    EXPECT_CALL(rf, _startWrite(_, Event::packetSize(), false))
            .WillOnce(DoAll(Invoke([&evt](const void *buf, uint8_t len, bool) {
                                ASSERT_EQ(len, Event::packetSize());
                                EventPacket expected{};
                                evt.toPacket(expected);
                                expected.tag = static_cast<uint8_t>(PacketTag::Event);
                                EXPECT_EQ(std::memcmp(buf, &expected, len), 0);
                            }),
                            Return(true)));
    EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rf, _startListening());

    controller.processRadio();
    EXPECT_TRUE(controller.getRadioQueue()->IsEmpty());
}

TEST_F(RadioControllerUnitTest, ProcessRadioDecodesCommandPacketIntoActionEvents)
{
    CommandPacket packet{};
    packet.count = 3;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    packet.commands[1] = static_cast<uint8_t>(CommandId::MOTOR_TURN_RIGHT);
    packet.commands[2] = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    controller.processRadio();

    Event e0{}, e1{}, e2{};
    ASSERT_TRUE(appQueue.dequeue(e0));
    ASSERT_TRUE(appQueue.dequeue(e1));
    ASSERT_TRUE(appQueue.dequeue(e2));

    EXPECT_EQ(e0.getEventId(), EventId::ACTION);
    EXPECT_EQ(e0.getPayload(), CommandId::MOTOR_FORWARD);
    EXPECT_EQ(e1.getEventId(), EventId::ACTION);
    EXPECT_EQ(e1.getPayload(), CommandId::MOTOR_TURN_RIGHT);
    EXPECT_EQ(e2.getEventId(), EventId::ACTION);
    EXPECT_EQ(e2.getPayload(), CommandId::MOTOR_STOP);
}

TEST_F(RadioControllerUnitTest, ProcessRadioDecodesTaggedEventPacket)
{
    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::ACTION);
    packet.payload = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memset(buf, 0, len);
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    controller.processRadio();

    EXPECT_EQ(appQueue.GetSize(), 1);
}

TEST_F(RadioControllerUnitTest, ProcessRadioRoutesTaggedTelemetryWithoutQueuing)
{
    TelemetryPacket telemetry{};
    telemetry.tag = static_cast<uint8_t>(PacketTag::Telemetry);
    telemetry.yaw = 12.5f;

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&telemetry](void *buf, uint8_t len) {
                std::memset(buf, 0, len);
                std::memcpy(buf, &telemetry, sizeof(telemetry));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    /* Telemetry is watched, never turned into an action event */
    EXPECT_TRUE(appQueue.IsEmpty());
    EXPECT_NE(out.find("Telemetry"), std::string::npos);
}

TEST_F(RadioControllerUnitTest, ProcessRadioAnswersAVersionRequest)
{
    VersionPacket request = {};
    request.tag = static_cast<uint8_t>(PacketTag::VersionRequest);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(VersionPacket)))
            .WillOnce(Invoke([&request](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(VersionPacket));
                std::memcpy(buf, &request, sizeof(request));
            }));

    EXPECT_CALL(rf, _stopListening());
    EXPECT_CALL(rf, _startWrite(_, sizeof(VersionPacket), false))
            .WillOnce(Invoke([](const void *buf, uint8_t len, bool) {
                VersionPacket answer = {};
                std::memcpy(&answer, buf, sizeof(answer));
                EXPECT_EQ(static_cast<uint8_t>(PacketTag::Version), answer.tag);
                EXPECT_EQ(kWireProtocolVersion, answer.wire);
                EXPECT_EQ(static_cast<uint16_t>(FW_VERSION), answer.build);
                EXPECT_EQ(0, answer.busy);
                EXPECT_STREQ(FW_BUILD, answer.version);
                return true;
            }));
    EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rf, _startListening());

    controller.processRadio();
}

TEST_F(RadioControllerUnitTest, VersionAnswerReportsAProgramStillQueued)
{
    Event pending = makeAction(CommandId::MOTOR_FORWARD);
    ASSERT_TRUE(appQueue.enqueue(pending));

    VersionPacket request = {};
    request.tag = static_cast<uint8_t>(PacketTag::VersionRequest);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(VersionPacket)))
            .WillOnce(Invoke([&request](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(VersionPacket));
                std::memcpy(buf, &request, sizeof(request));
            }));

    EXPECT_CALL(rf, _stopListening());
    EXPECT_CALL(rf, _startWrite(_, sizeof(VersionPacket), false))
            .WillOnce(Invoke([](const void *buf, uint8_t len, bool) {
                VersionPacket answer = {};
                std::memcpy(&answer, buf, sizeof(answer));
                EXPECT_EQ(1, answer.busy);
                return true;
            }));
    EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rf, _startListening());

    controller.processRadio();
}

TEST_F(RadioControllerUnitTest, ProcessRadioReportsAVersionAnswer)
{
    VersionPacket answer = {};
    answer.tag = static_cast<uint8_t>(PacketTag::Version);
    answer.wire = kWireProtocolVersion;
    answer.build = 42;
    std::strncpy(answer.version, "abc1234", sizeof(answer.version) - 1);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(VersionPacket)))
            .WillOnce(Invoke([&answer](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(VersionPacket));
                std::memcpy(buf, &answer, sizeof(answer));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    const std::string expected = std::string("version build 42 (abc1234), wire protocol v") +
                                 std::to_string(static_cast<int>(answer.wire));

    EXPECT_NE(out.find(expected), std::string::npos);
}

TEST_F(RadioControllerUnitTest, StatusRequestWithoutProviderIsIgnored)
{
    CarStatusPacket request = {};
    request.tag = static_cast<uint8_t>(PacketTag::StatusRequest);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CarStatusPacket)))
            .WillOnce(Invoke([&request](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CarStatusPacket));
                std::memcpy(buf, &request, sizeof(request));
            }));
    EXPECT_CALL(rf, _startWrite(_, _, _)).Times(0);

    controller.processRadio();
    EXPECT_EQ(controller.carStatusSequence(), 0U);
}

TEST_F(RadioControllerUnitTest, StatusRequestIsAnsweredByProvider)
{
    CarStatusPacket request = {};
    request.tag = static_cast<uint8_t>(PacketTag::StatusRequest);
    controller.setStatusProvider(fillTestStatus);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CarStatusPacket)))
            .WillOnce(Invoke([&request](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CarStatusPacket));
                std::memcpy(buf, &request, sizeof(request));
            }));

    EXPECT_CALL(rf, _stopListening());
    EXPECT_CALL(rf, _startWrite(_, sizeof(CarStatusPacket), false))
            .WillOnce(Invoke([](const void *buf, uint8_t len, bool) {
                CarStatusPacket answer = {};
                std::memcpy(&answer, buf, len);
                EXPECT_EQ(static_cast<uint8_t>(PacketTag::Status), answer.tag);
                EXPECT_EQ(1, answer.state);
                EXPECT_EQ(4, answer.movement);
                EXPECT_EQ(34, answer.speed);
                EXPECT_EQ(-5, answer.trim);
                EXPECT_EQ(2, answer.mainQueue);
                EXPECT_EQ(1, answer.priorityQueue);
                return true;
            }));
    EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rf, _startListening());

    controller.processRadio();
}

TEST_F(RadioControllerUnitTest, StatusAnswerIsStoredForTheStateCommand)
{
    CarStatusPacket answer = {};
    answer.tag = static_cast<uint8_t>(PacketTag::Status);
    answer.state = static_cast<uint8_t>(StateId::PROCESSING);
    answer.movement = 4;
    answer.speed = 34;
    answer.trim = -5;
    answer.mainQueue = 2;
    answer.priorityQueue = 1;

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CarStatusPacket)))
            .WillOnce(Invoke([&answer](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CarStatusPacket));
                std::memcpy(buf, &answer, sizeof(answer));
            }));

    controller.processRadio();

    ASSERT_EQ(controller.carStatusSequence(), 1U);
    EXPECT_EQ(controller.carStatus().state, static_cast<uint8_t>(StateId::PROCESSING));
    EXPECT_EQ(controller.carStatus().movement, 4);
    EXPECT_EQ(controller.carStatus().speed, 34);
    EXPECT_EQ(controller.carStatus().trim, -5);
    EXPECT_EQ(controller.carStatus().mainQueue, 2);
    EXPECT_EQ(controller.carStatus().priorityQueue, 1);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, QuietLeavesTheRadioSilent)
{
    uint8_t payload[sizeof(CommandPacket)] = {};

    EXPECT_CALL(rf, _stopListening());
    controller.setQuiet(true);
    ASSERT_TRUE(controller.isQuiet());

    /* No SPI traffic at all: nothing is read, nothing is loaded for TX */
    controller.processRadio();
    EXPECT_FALSE(controller.sendBuffer(payload, sizeof(payload)));

    EXPECT_CALL(rf, _startListening());
    controller.setQuiet(false);
    EXPECT_FALSE(controller.isQuiet());
}

TEST_F(RadioControllerUnitTest, ProcessRadioReassemblesLogFragments)
{
    uint8_t first[32] = {};
    uint8_t last[32] = {};

    first[0] = static_cast<uint8_t>(PacketTag::Log);
    first[1] = static_cast<uint8_t>(0x80 | 6); /* continuation, 6 bytes */
    std::memcpy(&first[2], "hello ", 6);

    last[0] = static_cast<uint8_t>(PacketTag::Log);
    last[1] = 5; /* final piece, 5 bytes */
    std::memcpy(&last[2], "world", 5);

    {
        InSequence seq;
        EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
                .WillOnce(
                        Invoke([&first](void *buf, uint8_t len) { std::memcpy(buf, first, len); }));
        EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
                .WillOnce(Invoke([&last](void *buf, uint8_t len) { std::memcpy(buf, last, len); }));
    }

    /* Nothing is printed while the line is only half received */
    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string halfway = testing::internal::GetCapturedStdout();
    EXPECT_EQ(halfway.find("hello"), std::string::npos);

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string done = testing::internal::GetCapturedStdout();
    EXPECT_NE(done.find("hello world"), std::string::npos);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, ProcessRadioDropsUnknownPacketTag)
{
    uint8_t unknown[32] = {};
    unknown[0] = 0xF0; /* neither a command count nor a known tag */
    unknown[1] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(
                    Invoke([&unknown](void *buf, uint8_t len) { std::memcpy(buf, unknown, len); }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_TRUE(appQueue.IsEmpty());
    EXPECT_NE(out.find("unknown packet tag"), std::string::npos);
}

TEST_F(RadioControllerUnitTest, CommandPacketRxStopsWhenAppQueueIsFull)
{
    fillAppQueue();

    CommandPacket packet{};
    packet.count = 2;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    packet.commands[1] = static_cast<uint8_t>(CommandId::MOTOR_BACKWARD);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    controller.processRadio();

    EXPECT_TRUE(appQueue.IsFull());
}

TEST_F(RadioControllerUnitTest, SendEventDropsWhenRadioQueueIsFull)
{
    fillRadioQueue();

    controller.sendEvent(makeAction(CommandId::MOTOR_STOP));

    EXPECT_EQ(controller.getRadioQueue()->GetSize(), kQueueCapacity);
}

TEST_F(RadioControllerUnitTest, SendBufferReturnsFalseOnWriteFailure)
{
    uint8_t payload[4] = { 1, 2, 3, 4 };

    EXPECT_CALL(rf, _stopListening());
    EXPECT_CALL(rf, _startWrite(payload, sizeof(payload), false)).WillOnce(Return(true));
    EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(false));
    EXPECT_CALL(rf, _startListening());

    EXPECT_FALSE(controller.sendBuffer(payload, sizeof(payload)));
}

TEST_F(RadioControllerUnitTest, SendTelemetryStaysOnCommandPipeAndStampsTag)
{
    TelemetryPacket telemetry{};
    bool stamped = false;

    /* No address switch any more: telemetry rides the writing pipe like
     * every other packet this device sends */
    EXPECT_CALL(rf, _openWritingPipe(_)).Times(0);

    {
        InSequence seq;
        EXPECT_CALL(rf, _stopListening());
        EXPECT_CALL(rf, _startWrite(_, sizeof(TelemetryPacket), false))
                .WillOnce(Invoke([&stamped](const void *buf, uint8_t len, bool) {
                    TelemetryPacket sent{};
                    /* A wrong length leaves stamped false, which fails the
                     * assertion below just as loudly */
                    if (len == sizeof(sent)) {
                        std::memcpy(&sent, buf, sizeof(sent));
                        stamped = (sent.tag == static_cast<uint8_t>(PacketTag::Telemetry));
                    }
                    return true;
                }));
        EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(true));
        EXPECT_CALL(rf, _startListening());
    }

    EXPECT_TRUE(controller.sendTelemetry(telemetry));
    EXPECT_TRUE(stamped);
    /* The tag is stamped on the copy: the caller's packet is untouched */
    EXPECT_EQ(telemetry.tag, 0);
}

TEST_F(RadioControllerUnitTest, SendTelemetryFailurePropagatesWithoutPipeSwitch)
{
    TelemetryPacket telemetry{};

    EXPECT_CALL(rf, _openWritingPipe(_)).Times(0);

    {
        InSequence seq;
        EXPECT_CALL(rf, _stopListening());
        EXPECT_CALL(rf, _startWrite(_, sizeof(TelemetryPacket), false)).WillOnce(Return(true));
        EXPECT_CALL(rf, _txStandBy(_, _)).WillOnce(Return(false));
        EXPECT_CALL(rf, _startListening());
    }

    EXPECT_FALSE(controller.sendTelemetry(telemetry));
}

TEST_F(RadioControllerUnitTest, InitReturnsEarlyWhenRadioBeginFails)
{
    EXPECT_CALL(rf, _begin()).WillOnce(Return(false));

    EXPECT_CALL(rf, _setPALevel(_, _)).Times(0);
    EXPECT_CALL(rf, _setDataRate(_)).Times(0);
    EXPECT_CALL(rf, _setRetries(_, _)).Times(0);
    EXPECT_CALL(rf, _setAddressWidth(_)).Times(0);
    EXPECT_CALL(rf, _setPayloadSize(_)).Times(0);
    EXPECT_CALL(rf, _openWritingPipe(_)).Times(0);
    EXPECT_CALL(rf, _openReadingPipe(_, _)).Times(0);
    EXPECT_CALL(rf, _powerUp()).Times(0);
    EXPECT_CALL(rf, _startListening()).Times(0);

    controller.init();

    /* A dead radio must not be polled: an all-zero SPI status reads as a
     * permanent packet stream, and sends have nowhere to go */
    EXPECT_CALL(rf, _available(_)).Times(0);
    controller.processRadio();
    uint8_t payload[sizeof(CommandPacket)] = {};
    EXPECT_FALSE(controller.sendBuffer(payload, sizeof(payload)));
    EXPECT_FALSE(controller.isChipConnected());
}

TEST_F(RadioControllerUnitTest, InvalidCommandPacketCountIsIgnored)
{
    CommandPacket invalidZero{};
    invalidZero.count = 0;

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&invalidZero](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &invalidZero, sizeof(invalidZero));
            }));

    controller.processRadio();
    EXPECT_TRUE(appQueue.IsEmpty());

    CommandPacket invalidOverflow{};
    invalidOverflow.count = static_cast<uint8_t>(BOX_MAX_PAYLOAD_COMMANDS + 1);
    invalidOverflow.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&invalidOverflow](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &invalidOverflow, sizeof(invalidOverflow));
            }));

    controller.processRadio();
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, SettersAndQuietModeAreCovered)
{
    controller.setOtaHandler(nullptr);
    controller.setProgramDoneHandler(nullptr);
    controller.setLogPeerPrefix("[peer] ");

    EXPECT_CALL(rf, _stopListening());
    controller.setQuiet(true);
    EXPECT_TRUE(controller.isQuiet());

    EXPECT_CALL(rf, _startListening());
    controller.setQuiet(false);
    EXPECT_FALSE(controller.isQuiet());

    /* Already listening: the second false must not touch the radio */
    controller.setQuiet(false);
}

TEST_F(RadioControllerUnitTest, ProcessRadioExpandsTheLoopZone)
{
    ProgramPacket program{};
    program.tag = static_cast<uint8_t>(PacketTag::Program);
    program.mainCount = 3;
    program.main[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    program.main[1] = static_cast<uint8_t>(CommandId::LOOP_CALL);
    program.main[2] = static_cast<uint8_t>(CommandId::MOTOR_BACKWARD);
    program.loopCount = 2;
    program.loop[0] = static_cast<uint8_t>(CommandId::MOTOR_TURN_LEFT);
    program.loop[1] = static_cast<uint8_t>(CommandId::MOTOR_TURN_RIGHT);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&program](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memset(buf, 0, len);
                std::memcpy(buf, &program, sizeof(program));
            }));

    controller.processRadio();

    /* The marker is replaced by the loop zone in place, so the car's queue
     * never sees LOOP_CALL itself */
    Event e0{}, e1{}, e2{}, e3{};
    ASSERT_TRUE(appQueue.dequeue(e0));
    ASSERT_TRUE(appQueue.dequeue(e1));
    ASSERT_TRUE(appQueue.dequeue(e2));
    ASSERT_TRUE(appQueue.dequeue(e3));

    EXPECT_EQ(e0.getPayload(), CommandId::MOTOR_FORWARD);
    EXPECT_EQ(e1.getPayload(), CommandId::MOTOR_TURN_LEFT);
    EXPECT_EQ(e2.getPayload(), CommandId::MOTOR_TURN_RIGHT);
    EXPECT_EQ(e3.getPayload(), CommandId::MOTOR_BACKWARD);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, AFullProgramFillsTheWholeQueue)
{
    ProgramPacket program{};
    program.tag = static_cast<uint8_t>(PacketTag::Program);
    program.mainCount = BOX_MAIN_SLOTS;
    program.loopCount = BOX_LOOP_SLOTS;

    for (uint8_t i = 0; i < program.mainCount; ++i) {
        program.main[i] = static_cast<uint8_t>(CommandId::LOOP_CALL);
    }
    for (uint8_t i = 0; i < program.loopCount; ++i) {
        program.loop[i] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    }

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&program](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memset(buf, 0, len);
                std::memcpy(buf, &program, sizeof(program));
            }));

    controller.processRadio();

    /* Twelve markers over eight pieces execute 96 commands, and the queue is
     * sized for exactly that many */
    EXPECT_EQ(appQueue.GetSize(), BOX_MAX_EXECUTED_COMMANDS);
    EXPECT_TRUE(appQueue.IsFull());
}

TEST_F(RadioControllerUnitTest, ProcessRadioDropsAnInvalidProgram)
{
    ProgramPacket program{};
    program.tag = static_cast<uint8_t>(PacketTag::Program);
    program.mainCount = static_cast<uint8_t>(BOX_MAIN_SLOTS + 1);
    program.main[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&program](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memset(buf, 0, len);
                std::memcpy(buf, &program, sizeof(program));
            }));

    controller.processRadio();

    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, ProcessRadioSkipsNoOpProgramCommands)
{
    ProgramPacket program{};
    program.tag = static_cast<uint8_t>(PacketTag::Program);
    program.mainCount = 3;
    program.main[0] = static_cast<uint8_t>(CommandId::NONE);
    program.main[1] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    program.main[2] = static_cast<uint8_t>(CommandId::LOOP_CALL);
    program.loopCount = 2;
    program.loop[0] = static_cast<uint8_t>(CommandId::NONE);
    program.loop[1] = static_cast<uint8_t>(CommandId::LOOP_CALL);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&program](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memset(buf, 0, len);
                std::memcpy(buf, &program, sizeof(program));
            }));

    controller.processRadio();

    /* Padding bytes and markers never become actions, even when a malformed
     * loop zone carries a marker of its own */
    EXPECT_EQ(appQueue.GetSize(), 1);
    Event evt{};
    ASSERT_TRUE(appQueue.dequeue(evt));
    EXPECT_EQ(evt.getPayload(), CommandId::MOTOR_FORWARD);
}

TEST_F(RadioControllerUnitTest, ProgramWithoutAnAppQueueDoesNotCrash)
{
    RadioController noQueue(rf, nullptr, gbox_pipe_name, gcar_pipe_name);
    CommandPacket packet{};
    packet.count = 1;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    noQueue.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("app queue unavailable"), std::string::npos);
}

namespace
{
int programDoneCalls = 0;
int otaCalls = 0;
uint8_t otaKind = 0;

void countProgramDone()
{
    ++programDoneCalls;
}

void captureOta(const OtaPacket &packet)
{
    ++otaCalls;
    otaKind = packet.kind;
}
} /* namespace */

TEST_F(RadioControllerUnitTest, ProcessRadioReportsProgramDoneToItsHandler)
{
    programDoneCalls = 0;
    controller.setProgramDoneHandler(countProgramDone);

    uint8_t packet[32] = {};
    packet[0] = static_cast<uint8_t>(PacketTag::ProgramDone);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) { std::memcpy(buf, packet, len); }));

    controller.processRadio();

    /* The car's end notice is handed to the application, never queued */
    EXPECT_EQ(programDoneCalls, 1);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, ProcessRadioHandsOtaPacketsToItsHandler)
{
    otaCalls = 0;
    otaKind = 0;
    controller.setOtaHandler(captureOta);

    OtaPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Ota);
    packet.kind = 7;

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(packet));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    controller.processRadio();

    EXPECT_EQ(otaCalls, 1);
    EXPECT_EQ(otaKind, 7);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, ProcessRadioWarnsOnlyOnceAboutOtaWithoutAReceiver)
{
    OtaPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Ota);

    EXPECT_CALL(rf, _available(_)).Times(2).WillRepeatedly(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .Times(2)
            .WillRepeatedly(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(packet));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    /* A transfer is thousands of packets: one warning, not one per packet */
    const size_t first = out.find("no receiver");
    ASSERT_NE(first, std::string::npos);
    EXPECT_EQ(out.find("no receiver", first + 1), std::string::npos);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(RadioControllerUnitTest, EventWithoutAnAppQueueDoesNotCrash)
{
    RadioController noQueue(rf, nullptr, gbox_pipe_name, gcar_pipe_name);

    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::ACTION);
    packet.payload = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                std::memset(buf, 0, len);
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    noQueue.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("app queue unavailable"), std::string::npos);
}

TEST_F(RadioControllerUnitTest, EventIsDroppedWhenTheAppQueueIsFull)
{
    fillAppQueue();

    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::ACTION);
    packet.payload = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                std::memset(buf, 0, len);
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("app queue full"), std::string::npos);
    EXPECT_TRUE(appQueue.IsFull());
}

TEST_F(RadioControllerUnitTest, ProcessRadioTruncatesAnOverlongLogLine)
{
    uint8_t fragments[4][32] = {};

    /* 64-byte reassembly buffer, 28-byte fragments: the third one no longer
     * fits, and the empty final one flushes the line anyway */
    for (int index = 0; index < 3; ++index) {
        fragments[index][0] = static_cast<uint8_t>(PacketTag::Log);
        fragments[index][1] = static_cast<uint8_t>(0x80 | 28);
        std::memset(&fragments[index][2], 'x', 28);
    }
    fragments[3][0] = static_cast<uint8_t>(PacketTag::Log);
    fragments[3][1] = 0;

    {
        InSequence seq;
        for (auto &fragment : fragments) {
            uint8_t *data = &fragment[0];
            EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
            EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
                    .WillOnce(Invoke(
                            [data](void *buf, uint8_t len) { std::memcpy(buf, data, len); }));
        }
    }

    testing::internal::CaptureStdout();
    for (int index = 0; index < 4; ++index) {
        controller.processRadio();
    }
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("log line too long"), std::string::npos);
}

TEST_F(RadioControllerUnitTest, ProcessRadioNamesThePeerOnLogLines)
{
    controller.setLogPeerPrefix("car> ");

    uint8_t fragment[32] = {};
    fragment[0] = static_cast<uint8_t>(PacketTag::Log);
    fragment[1] = 2;
    std::memcpy(&fragment[2], "hi", 2);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke(
                    [&fragment](void *buf, uint8_t len) { std::memcpy(buf, fragment, len); }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("car> hi"), std::string::npos);
}

TEST_F(RadioControllerUnitTest, UrgentCommandsRouteToPriorityQueue)
{
    PriorityEventQueue priorityQueue;
    RadioController prioritized(rf, &appQueue, gbox_pipe_name, gcar_pipe_name, &priorityQueue);

    CommandPacket packet{};
    packet.count = 3;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    packet.commands[1] = static_cast<uint8_t>(CommandId::MOTOR_STOP);
    packet.commands[2] = static_cast<uint8_t>(CommandId::QUEUE_CLEAR);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    prioritized.processRadio();

    EXPECT_EQ(appQueue.GetSize(), 1);
    EXPECT_EQ(priorityQueue.GetSize(), 2);

    Event movement{};
    Event first{};
    Event second{};
    ASSERT_TRUE(appQueue.dequeue(movement));
    ASSERT_TRUE(priorityQueue.dequeue(first));
    ASSERT_TRUE(priorityQueue.dequeue(second));
    EXPECT_EQ(movement.getPayload(), CommandId::MOTOR_FORWARD);
    EXPECT_EQ(first.getPayload(), CommandId::MOTOR_STOP);
    EXPECT_EQ(second.getPayload(), CommandId::QUEUE_CLEAR);
}

TEST_F(RadioControllerUnitTest, ClearCommandWipesTheQueueBeforeTheStop)
{
    Event pending = makeAction(CommandId::MOTOR_FORWARD);
    ASSERT_TRUE(appQueue.enqueue(pending));
    ASSERT_TRUE(appQueue.enqueue(pending));
    ASSERT_EQ(appQueue.GetSize(), 2);

    CommandPacket packet{};
    packet.count = 2;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_STOP);
    packet.commands[1] = static_cast<uint8_t>(CommandId::QUEUE_CLEAR);

    EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .WillOnce(Invoke([&packet](void *buf, uint8_t len) {
                ASSERT_EQ(len, sizeof(CommandPacket));
                std::memcpy(buf, &packet, sizeof(packet));
            }));

    controller.processRadio();

    /* The two pending movements are gone, and the stop is now at the head:
     * the car does not have to finish the partial program first */
    ASSERT_EQ(appQueue.GetSize(), 2);
    Event first{}, second{};
    ASSERT_TRUE(appQueue.dequeue(first));
    ASSERT_TRUE(appQueue.dequeue(second));
    EXPECT_EQ(first.getPayload(), CommandId::MOTOR_STOP);
    EXPECT_EQ(second.getPayload(), CommandId::QUEUE_CLEAR);
}
