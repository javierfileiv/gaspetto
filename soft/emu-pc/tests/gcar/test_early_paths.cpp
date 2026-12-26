/* Paths the car already had before the box LED refactor: the RX switch from
 * the radio side, the GCar entry points, and the small blocks that only a
 * hardware-free test can reach. They live in their own file so the per-area
 * test files keep their history, and the names are distinct from theirs. */

#include "CommandPacket.h"
#include "Events.h"
#include "IMUOrientation.h"
#include "OtaProtocol.h"
#include "RadioController.h"
#include "config_event.h"
#include "config_radio.h"
#include "fixture.h"
#include "mock_Arduino.h"
#include "mock_RF24.h"

#include <cstring>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

using testing::_;
using testing::Invoke;
using testing::NiceMock;
using testing::Return;
using testing::StrictMock;

namespace
{
class EarlyRadioTest : public ::testing::Test {
protected:
    EventQueue appQueue;
    NiceMock<MockArduino> arduino;
    StrictMock<MockRF24> rf{ 10000000 };
    RadioController controller{ rf, &appQueue, gbox_pipe_name, gcar_pipe_name };

    void expectPacket(const void *packet, uint8_t length)
    {
        EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
                .WillOnce(Invoke([packet, length](void *buffer, uint8_t readLength) {
                    std::memset(buffer, 0, readLength);
                    std::memcpy(buffer, packet, length);
                }));
    }
};
} /* namespace */

TEST_F(EarlyRadioTest, IrqReportNeverBecomesAnAction)
{
    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::IRQ_TEST);

    expectPacket(&packet, sizeof(packet));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("[irq]"), std::string::npos);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(EarlyRadioTest, EventWithoutAnAppQueueIsDropped)
{
    RadioController unqueued(rf, nullptr, gbox_pipe_name, gcar_pipe_name);

    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::ACTION);
    packet.payload = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    expectPacket(&packet, sizeof(packet));

    testing::internal::CaptureStdout();
    unqueued.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("app queue unavailable"), std::string::npos);
}

TEST_F(EarlyRadioTest, EventIsDroppedWhenTheAppQueueIsFull)
{
    for (uint8_t index = 0; index < QUEUE_SIZE; ++index) {
        Event event{ EventId::ACTION, CommandId::MOTOR_FORWARD };
        ASSERT_TRUE(appQueue.enqueue(event));
    }
    ASSERT_TRUE(appQueue.IsFull());

    EventPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Event);
    packet.eventId = static_cast<uint8_t>(EventId::ACTION);
    packet.payload = static_cast<uint8_t>(CommandId::MOTOR_STOP);

    expectPacket(&packet, sizeof(packet));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("app queue full"), std::string::npos);
    EXPECT_TRUE(appQueue.IsFull());
}

TEST_F(EarlyRadioTest, OtaPacketReachesItsHandler)
{
    static int calls = 0;
    static uint8_t kind = 0;
    calls = 0;
    kind = 0;

    controller.setOtaHandler([](const OtaPacket &packet) {
        ++calls;
        kind = packet.kind;
    });

    OtaPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Ota);
    packet.kind = 9;

    expectPacket(&packet, sizeof(packet));

    controller.processRadio();

    EXPECT_EQ(calls, 1);
    EXPECT_EQ(kind, 9);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(EarlyRadioTest, OtaWithoutAReceiverWarnsOnlyOnce)
{
    OtaPacket packet{};
    packet.tag = static_cast<uint8_t>(PacketTag::Ota);

    EXPECT_CALL(rf, _available(_)).Times(2).WillRepeatedly(Return(true));
    EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
            .Times(2)
            .WillRepeatedly(Invoke([&packet](void *buffer, uint8_t readLength) {
                std::memset(buffer, 0, readLength);
                std::memcpy(buffer, &packet, sizeof(packet));
            }));

    testing::internal::CaptureStdout();
    controller.processRadio();
    controller.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    const size_t first = output.find("no receiver");
    ASSERT_NE(first, std::string::npos);
    EXPECT_EQ(output.find("no receiver", first + 1), std::string::npos);
}

TEST_F(EarlyRadioTest, OverlongLogLineIsTruncated)
{
    uint8_t fragments[4][32] = {};

    /* 64-byte reassembly buffer, 28-byte pieces: the third no longer fits and
     * the empty final one flushes the line */
    for (int index = 0; index < 3; ++index) {
        fragments[index][0] = static_cast<uint8_t>(PacketTag::Log);
        fragments[index][1] = static_cast<uint8_t>(0x80 | 28);
        std::memset(&fragments[index][2], 'x', 28);
    }
    fragments[3][0] = static_cast<uint8_t>(PacketTag::Log);
    fragments[3][1] = 0;

    {
        testing::InSequence sequence;
        for (auto &fragment : fragments) {
            uint8_t *data = &fragment[0];
            EXPECT_CALL(rf, _available(_)).WillOnce(Return(true));
            EXPECT_CALL(rf, _read(_, sizeof(CommandPacket)))
                    .WillOnce(Invoke([data](void *buffer, uint8_t readLength) {
                        std::memcpy(buffer, data, readLength);
                    }));
        }
    }

    testing::internal::CaptureStdout();
    for (int index = 0; index < 4; ++index) {
        controller.processRadio();
    }
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("log line too long"), std::string::npos);
}

TEST_F(EarlyRadioTest, ChipIsReportedConnectedOnTheHost)
{
    EXPECT_TRUE(controller.isChipConnected());
}

TEST_F(Fixture, TurnInPlaceAndTurnByReachTheController)
{
    expect_turn_in_place(90.0f, 120.0f, 500);
    gaspettoCar.setMotorTurnInPlace(90.0f, 120.0f, 500);

    expect_turn_by(30.0f, 100.0f, 0);
    gaspettoCar.setMotorTurnBy(30.0f, 100.0f, 0);
}

TEST_F(Fixture, PostEventRefusesWhenTheQueueIsFull)
{
    for (uint16_t index = 0; index < QUEUE_SIZE; ++index) {
        ASSERT_EQ(gaspettoCar.postEvent(forwardEvent), 0);
    }

    /* A normal movement is refused, but an urgent stop still has its own queue */
    EXPECT_EQ(gaspettoCar.postEvent(leftEvent), -1);
    EXPECT_EQ(gaspettoCar.postEvent(stopEvent), 0);
}

TEST_F(Fixture, ProcessingStateIgnoresASecondMotorCommand)
{
    gaspettoCar.postEvent(forwardEvent);
    set_exit_low_power_mode();

    expect_process_radio_no_event();
    expect_update_movement();
    expect_move_forward(INITIAL_MOTOR_SPEED, MOTOR_TIMEOUT_MS);
    expect_target_not_reached();
    gaspettoCar.work();
    ASSERT_EQ(gaspettoCar.getCurrentState(), &processingState);

    gaspettoCar.postEvent(leftEvent);
    expect_process_radio_no_event();
    expect_update_movement();
    expect_target_not_reached();
    gaspettoCar.work();

    /* The second command is seen and dropped, the movement keeps running */
    ASSERT_EQ(gaspettoCar.getCurrentState(), &processingState);
}

TEST(EarlyImuTest, ZeroYawResetsTheAngle)
{
    NiceMock<MockArduino> arduino;
    IMUOrientation imu;

    imu.zeroYaw();

    EXPECT_FLOAT_EQ(imu.yaw(), 0.0f);
}

TEST_F(EarlyRadioTest, ProgramDoneReachesItsHandlerEarly)
{
    static int calls = 0;
    calls = 0;

    controller.setProgramDoneHandler([]() { ++calls; });

    uint8_t packet[32] = {};
    packet[0] = static_cast<uint8_t>(PacketTag::ProgramDone);

    expectPacket(packet, sizeof(packet));

    controller.processRadio();

    EXPECT_EQ(calls, 1);
    EXPECT_TRUE(appQueue.IsEmpty());
}

TEST_F(Fixture, ProgramDoneCallbackFiresWhenTheQueueDrainsEarly)
{
    static int calls = 0;
    calls = 0;

    gaspettoCar.setProgramDoneCallback([]() { ++calls; });

    gaspettoCar.postEvent(forwardEvent);
    set_exit_low_power_mode();

    expect_process_radio_no_event();
    expect_update_movement();
    expect_move_forward(INITIAL_MOTOR_SPEED, MOTOR_TIMEOUT_MS);
    expect_target_not_reached();
    gaspettoCar.work();

    expect_process_radio_no_event();
    expect_update_movement();
    expect_target_reached();
    gaspettoCar.work();

    EXPECT_EQ(calls, 1);
}
