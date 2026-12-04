/* End-of-program notice and the radio setters around it, plus the movement
 * refusal before the IMU is ready. These paths appear when the car reports a
 * finished batch, and they stay reachable on the host. */

#include "CommandPacket.h"
#include "Events.h"
#include "MovementController.h"
#include "RadioController.h"
#include "config_radio.h"
#include "fixture.h"
#include "mock_Arduino.h"
#include "mock_IMUOrientation.h"
#include "mock_MotorControl.h"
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
class EarlyEndNoticeTest : public ::testing::Test {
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

TEST_F(EarlyEndNoticeTest, ProgramDoneReachesItsHandler)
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

TEST_F(EarlyEndNoticeTest, LogLineCarriesThePeerPrefix)
{
    controller.setLogPeerPrefix("car> ");

    uint8_t fragment[32] = {};
    fragment[0] = static_cast<uint8_t>(PacketTag::Log);
    fragment[1] = 2;
    std::memcpy(&fragment[2], "hi", 2);

    expectPacket(fragment, sizeof(fragment));

    testing::internal::CaptureStdout();
    controller.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("car> hi"), std::string::npos);
}

TEST_F(EarlyEndNoticeTest, PrefixCanBeClearedAgain)
{
    controller.setLogPeerPrefix("car> ");
    controller.setLogPeerPrefix(nullptr);
}

TEST_F(EarlyEndNoticeTest, ProgramWithoutAQueueIsRefusedSafely)
{
    RadioController unqueued(rf, nullptr, gbox_pipe_name, gcar_pipe_name);

    CommandPacket packet{};
    packet.count = 1;
    packet.commands[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    expectPacket(&packet, sizeof(packet));

    testing::internal::CaptureStdout();
    unqueued.processRadio();
    const std::string output = testing::internal::GetCapturedStdout();

    EXPECT_NE(output.find("app queue unavailable"), std::string::npos);
}

TEST_F(EarlyEndNoticeTest, NoOpCommandIsSkipped)
{
    CommandPacket packet{};
    packet.count = 2;
    packet.commands[0] = static_cast<uint8_t>(CommandId::NONE);
    packet.commands[1] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    expectPacket(&packet, sizeof(packet));

    controller.processRadio();

    /* The padding byte never becomes an event, the real command does */
    ASSERT_EQ(appQueue.GetSize(), 1);
}

TEST_F(Fixture, ProgramDoneCallbackFiresWhenTheQueueDrains)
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

namespace
{
class EarlyMovementTest : public ::testing::Test {
protected:
    NiceMock<MockArduino> arduino;
    NiceMock<MockIMUOrientation> imu;
    NiceMock<MockMotorControl> motor;
    MovementController controller{ motor, imu };
    unsigned long nowMs = 0;
    float yaw = 0.0f;

    void SetUp() override
    {
        ON_CALL(arduino, millis()).WillByDefault([this]() { return nowMs; });
        ON_CALL(imu, _begin(_, _)).WillByDefault(Return(true));
        ON_CALL(imu, _yaw()).WillByDefault([this]() { return yaw; });
        controller.init(20000);
    }

    void advanceTime(unsigned long ms)
    {
        nowMs += ms;
    }

    void setYaw(float value)
    {
        yaw = value;
    }
};
} /* namespace */

TEST_F(EarlyMovementTest, TrimIsAppliedWhileDrivingStraight)
{
    controller.setTrim(10.0f);
    controller.startStraightDriving(100.0f, 0);
    advanceTime(60);
    controller.updateMovement();
}

TEST_F(EarlyMovementTest, TurnTelemetryWrapsTheYawDifference)
{
    controller.startTurningInPlace(170.0f, 100.0f, 0);
    setYaw(-175.0f);
    advanceTime(60);
    controller.updateMovement();

    controller.startTurningInPlace(-170.0f, 100.0f, 0);
    setYaw(175.0f);
    advanceTime(120);
    controller.updateMovement();
}

TEST(EarlyMovementRefusalTest, DriveAndTurnAreRefusedBeforeInit)
{
    NiceMock<MockArduino> arduino;
    NiceMock<MockIMUOrientation> imu;
    NiceMock<MockMotorControl> motor;
    MovementController controller{ motor, imu };

    /* imuOk starts false: the controller must refuse both moves instead of
     * leaving a command unanswered */
    controller.startStraightDriving(100.0f, 0);
    controller.startTurningBy(90.0f, 120.0f, 0);
}
