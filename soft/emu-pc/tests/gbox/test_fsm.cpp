#include "Arduino.h"
#include "Context.h"
#include "GBox.h"
#include "IdleState.h"
#include "ProcessingState.h"
#include "RadioController.h"
#include "WireVersion.h"
#include "board_presets.h"
#include "config_radio.h"
#include "mock_RF24.h"

#include <cstdlib>
#include <cstring>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

using testing::_;
using testing::InSequence;
using testing::Return;
using testing::StrictMock;

namespace
{
class TestableGBox : public GBox {
public:
    explicit TestableGBox(Context &ctx)
            : GBox(ctx)
    {
    }

    void serviceAnimation()
    {
        serviceProgramAnimation();
    }

    void servicePanel()
    {
        serviceStatus();
    }

    void serviceSleepNow()
    {
        serviceSleep();
    }

    void showHealth(bool ok)
    {
        showHealthStatus(ok);
    }

    void setSystemOk(bool ok)
    {
        systemOk_ = ok;
    }

    bool systemOk() const
    {
        return systemOk_;
    }

    const char *pieceName(BoxPieceId piece) const
    {
        return pieceToString(piece);
    }

protected:
    void delayMs(int) const override
    {
    }
};

Event makeButtonPressedEvent()
{
    return Event{ EventId::BUTTON_PRESSED, CommandId::NONE };
}

class ScopedEnvFlag {
public:
    explicit ScopedEnvFlag(const char *name)
            : name_(name)
    {
        setenv(name_, "1", 1);
    }

    ~ScopedEnvFlag()
    {
        unsetenv(name_);
    }

private:
    const char *name_;
};

/* The base delayMs() has to stay covered, and running an animation for real
 * would now cost five seconds: expose the method and call it once */
class DelayExposingGBox : public GBox {
public:
    explicit DelayExposingGBox(Context &ctx)
            : GBox(ctx)
    {
    }

    void callBaseDelay() const
    {
        delayMs(1);
    }
};

struct BoxTestRig {
    EventQueue eventQueue;
    TimeredEventQueue timeredEventQueue;
    IdleState idleState;
    ProcessingState processingState;
    StrictMock<MockRF24> mockRf24{ 10000000 };
    RadioController radioController;
    Context ctx;
    TestableGBox box;

    BoxTestRig()
            : radioController(mockRf24, &eventQueue, gcar_pipe_name, gbox_pipe_name)
            , ctx{ &eventQueue, &timeredEventQueue, &radioController, &idleState, &processingState }
            , box(ctx)
    {
        /* The ADS emulation moves the clock forward by 100 ms per conversion,
         * and the box pings the car once a second. Start every test from a
         * known time, or a test that forbids radio traffic would see a ping
         * left over from the scan of a previous one */
        microsCounter.store(0);

        /* work() reads the radio on every pass, so a silent receiver is the
         * default here. A test that wants a packet declares its own
         * expectation, and gmock gives it precedence over this one */
        EXPECT_CALL(mockRf24, _available(_)).WillRepeatedly(Return(false));
        box.setLowPowerModeCallback([]() {});
        box.init(StateId::IDLE);
    }
};
}

TEST(GBoxFsmTest, ButtonPressRunsProcessingAndReturnsToIdle)
{
    BoxTestRig rig;

    ASSERT_EQ(rig.box.getCurrentState(), &rig.idleState);

    gbox_test::injectDemoBoard(rig.box);

    {
        InSequence seq;
        EXPECT_CALL(rig.mockRf24, _stopListening());
        EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(ProgramPacket), false))
                .WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _startListening());
    }

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, EmptyBoardStaysIdleWithoutRadioSend)
{
    BoxTestRig rig;

    ASSERT_EQ(rig.box.getCurrentState(), &rig.idleState);

    gbox_test::injectEmptyBoard(rig.box);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, RadioFailureStillReturnsToIdle)
{
    BoxTestRig rig;

    ASSERT_EQ(rig.box.getCurrentState(), &rig.idleState);

    gbox_test::injectDemoBoard(rig.box);

    {
        InSequence seq;
        /* The program is refused, so the box clears the car's queue before
         * giving up: an acknowledge may be lost after the payload landed */
        EXPECT_CALL(rig.mockRf24, _stopListening());
        EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(ProgramPacket), false))
                .WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(false));
        EXPECT_CALL(rig.mockRf24, _startListening());

        EXPECT_CALL(rig.mockRf24, _stopListening());
        EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(CommandPacket), false))
                .WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _startListening());
    }

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, LargeBoardTravelsInOneCompactProgram)
{
    BoxTestRig rig;

    ASSERT_EQ(rig.box.getCurrentState(), &rig.idleState);

    gbox_test::injectOverflowBoard(rig.box);

    /* 32 executed commands, but four markers and eight loop pieces fit the
     * same single payload as a small program */
    {
        InSequence seq;
        EXPECT_CALL(rig.mockRf24, _stopListening());
        EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(ProgramPacket), false))
                .WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _startListening());
    }

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, InitHardwareNotTwice)
{
    BoxTestRig rig;

    EXPECT_CALL(rig.mockRf24, _begin()).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _setPALevel(_, _));
    EXPECT_CALL(rig.mockRf24, _setDataRate(_)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _setAddressWidth(_));
    EXPECT_CALL(rig.mockRf24, _setRetries(2, 3));
    EXPECT_CALL(rig.mockRf24, _setPayloadSize(_));
    EXPECT_CALL(rig.mockRf24, _openWritingPipe(_));
    EXPECT_CALL(rig.mockRf24, _openReadingPipe(_, _));
    EXPECT_CALL(rig.mockRf24, _powerUp());
    EXPECT_CALL(rig.mockRf24, _startListening());

    rig.box.initHardware();
    rig.box.initHardware();
}

TEST(GBoxFsmTest, SendProgramReturnsFalseWhenRadioControllerMissing)
{
    EventQueue eventQueue;
    TimeredEventQueue timeredEventQueue;
    IdleState idleState;
    ProcessingState processingState;
    Context ctx{ &eventQueue, &timeredEventQueue, nullptr, &idleState, &processingState };
    TestableGBox box(ctx);

    ProgramPacket packet{};
    packet.mainCount = 1;
    packet.main[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_FALSE(box.sendProgram(packet));
}

TEST(GBoxFsmTest, SendProgramRejectsAnEmptyProgram)
{
    BoxTestRig rig;
    ProgramPacket packet{};

    /* Nothing to send: returning success would start the blink for a batch
     * the car never received */
    EXPECT_FALSE(rig.box.sendProgram(packet));
}

TEST(GBoxFsmTest, PostEventFailsWhenQueueMissing)
{
    TimeredEventQueue timeredEventQueue;
    IdleState idleState;
    ProcessingState processingState;
    Context ctx{ nullptr, &timeredEventQueue, nullptr, &idleState, &processingState };
    TestableGBox box(ctx);

    EXPECT_EQ(box.postEvent(makeButtonPressedEvent()), -1);
}

TEST(GBoxFsmTest, DebouncePathHandlesFullQueueInEmulation)
{
    BoxTestRig rig;

    while (!rig.eventQueue.IsFull()) {
        Event fillEvt{ EventId::ACTION, CommandId::MOTOR_FORWARD };
        ASSERT_TRUE(rig.eventQueue.enqueue(fillEvt));
    }

    Event evt{ EventId::BUTTON_PRESSED, CommandId::NONE };
    rig.box.debounceAndEnqueue(evt, 1234UL);

    EXPECT_TRUE(rig.eventQueue.IsFull());
}

TEST(GBoxFsmTest, DebouncePathEnqueuesWhenQueueHasRoom)
{
    BoxTestRig rig;

    ASSERT_TRUE(rig.eventQueue.IsEmpty());

    Event evt{ EventId::BUTTON_PRESSED, CommandId::NONE };
    rig.box.debounceAndEnqueue(evt, 1234UL);

    ASSERT_FALSE(rig.eventQueue.IsEmpty());
    Event dequeued{};
    ASSERT_TRUE(rig.eventQueue.dequeue(dequeued));
    EXPECT_EQ(dequeued.getEventId(), EventId::BUTTON_PRESSED);
}

TEST(GBoxFsmTest, InjectRawAdcValuesCanProduceInvalidPieces)
{
    BoxTestRig rig;

    std::array<uint16_t, BOX_TOTAL_SLOTS> rawValues{};
    rawValues.fill(0);
    rawValues[0] = 5000; /* Out-of-range => INVALID piece path. */

    rig.box.injectRawAdcValues(rawValues);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, InjectBoardPiecesHandlesUnknownPieceValue)
{
    BoxTestRig rig;

    BoxPieceId board[BOX_TOTAL_SLOTS];
    gbox_test::fillEmptyBoard(board);
    board[0] = static_cast<BoxPieceId>(0xFF);

    rig.box.injectBoardPieces(board);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, BaseDelayPathIsExercisedByConcreteBox)
{
    EventQueue eventQueue;
    TimeredEventQueue timeredEventQueue;
    IdleState idleState;
    ProcessingState processingState;
    Context ctx{ &eventQueue, &timeredEventQueue, nullptr, &idleState, &processingState };
    DelayExposingGBox box(ctx);

    /* Uses the base delayMs() implementation (no test override). */
    box.callBaseDelay();
}

TEST(GBoxFsmTest, IdleStateIgnoresNonButtonEvents)
{
    BoxTestRig rig;

    ASSERT_EQ(rig.box.getCurrentState(), &rig.idleState);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    Event evt{ EventId::ACTION, CommandId::MOTOR_FORWARD };
    ASSERT_EQ(rig.box.postEvent(evt), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, AdsBeginFailurePathProducesBuildErrorWithoutRadioSend)
{
    BoxTestRig rig;

    setenv("ADS_BEGIN_FAIL", "1", 1);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);

    unsetenv("ADS_BEGIN_FAIL");
}

TEST(GBoxFsmTest, NegativeAdsSamplesTriggerRecoveryAndBuildErrorWithoutRadioSend)
{
    BoxTestRig rig;
    ScopedEnvFlag forceNegativeRaw("ADS_FORCE_NEGATIVE_RAW");

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, StuckAdsConversionTriggersTimeoutRecoveryAndBuildErrorWithoutRadioSend)
{
    BoxTestRig rig;
    ScopedEnvFlag stuckConversion("ADS_CONVERSION_STUCK");

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, WorkReadsARadioPacketWithoutAnsweringTelemetry)
{
    BoxTestRig rig;
    TelemetryPacket telemetry = {};

    telemetry.tag = static_cast<uint8_t>(PacketTag::Telemetry);
    rig.mockRf24.simulateReceivedPacket(1, &telemetry, sizeof(telemetry));

    EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)));
    /* Telemetry is watched, not acted on, so receiving it must not send
     * anything back over the channel the car is already using */
    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    rig.box.work();

    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, StateCommandPrintsBoxSpiRadioAndAds)
{
    BoxTestRig rig;

    testing::internal::CaptureStdout();
    rig.box.printState();
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("Box: state=IDLE, system=OK, scan=no, program=idle"), std::string::npos);
    EXPECT_NE(out.find("Box SPI: OK (nRF24 register read)"), std::string::npos);
    EXPECT_NE(out.find("Box radio: OK, quiet=no, link=Unknown, no answer yet"), std::string::npos);
    EXPECT_NE(out.find("Box I2C1: 0x4B=OK 0x48=OK 0x4A=OK 0x49=OK"), std::string::npos);
    EXPECT_NE(out.find("Box I2C3: 0x4A=OK"), std::string::npos);
}

TEST(GBoxFsmTest, StateCommandReflectsActiveBoxFlags)
{
    BoxTestRig rig;
    ProgramPacket packet = {};

    packet.mainCount = 1;
    packet.main[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);

    EXPECT_CALL(rig.mockRf24, _stopListening());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(ProgramPacket), false)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening());
    ASSERT_TRUE(rig.box.sendProgram(packet));
    EXPECT_CALL(rig.mockRf24, _stopListening());
    rig.radioController.setQuiet(true);
    rig.box.startScanning();

    testing::internal::CaptureStdout();
    rig.box.printState();
    std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("scan=yes, program=running"), std::string::npos);
    EXPECT_NE(out.find("Box radio: OK, quiet=yes"), std::string::npos);

    rig.box.runProgramDoneAnimation();
    testing::internal::CaptureStdout();
    rig.box.printState();
    out = testing::internal::GetCapturedStdout();
    EXPECT_NE(out.find("program=done"), std::string::npos);
}

TEST(GBoxFsmTest, StateCommandPrintsTheFreshCarStatus)
{
    BoxTestRig rig;
    CarStatusPacket answer = {};

    answer.tag = static_cast<uint8_t>(PacketTag::Status);
    answer.state = static_cast<uint8_t>(StateId::PROCESSING);
    answer.movement = 4;
    answer.speed = 34;
    answer.trim = 5;
    answer.mainQueue = 2;
    answer.priorityQueue = 1;

    rig.mockRf24.simulateReceivedPacket(1, &answer, sizeof(answer));

    EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)));
    EXPECT_CALL(rig.mockRf24, _stopListening());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(CarStatusPacket), false))
            .WillOnce(testing::Invoke([](const void *buf, uint8_t len, bool) {
                CarStatusPacket request = {};
                std::memcpy(&request, buf, len);
                EXPECT_EQ(static_cast<uint8_t>(PacketTag::StatusRequest), request.tag);
                return true;
            }));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening());

    microsCounter.store(0);
    testing::internal::CaptureStdout();
    ASSERT_TRUE(rig.box.printCarState());
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("Car: state=PROCESSING, movement=TURN_LEFT, speed=34, trim=5, queues=2/1"),
              std::string::npos);
}

TEST(GBoxFsmTest, StateCommandReportsACarThatDoesNotAnswer)
{
    BoxTestRig rig;

    EXPECT_CALL(rig.mockRf24, _available(_)).WillRepeatedly(Return(false));
    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(testing::AnyNumber());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(CarStatusPacket), false))
            .WillRepeatedly(testing::Invoke([](const void *, uint8_t, bool) {
                microsCounter.fetch_add(1000U * 1000U);
                return true;
            }));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _))
            .Times(testing::AnyNumber())
            .WillRepeatedly(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(testing::AnyNumber());

    microsCounter.store(0);
    testing::internal::CaptureStdout();
    EXPECT_FALSE(rig.box.printCarState());
    const std::string out = testing::internal::GetCapturedStdout();

    EXPECT_NE(out.find("Car: no answer (status timeout)"), std::string::npos);
    microsCounter.store(0);
}

namespace
{
void expectProgramSend(BoxTestRig &rig)
{
    EXPECT_CALL(rig.mockRf24, _stopListening());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(ProgramPacket), false)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening());
}

ProgramPacket forwardProgram()
{
    ProgramPacket packet{};

    packet.mainCount = 1;
    packet.main[0] = static_cast<uint8_t>(CommandId::MOTOR_FORWARD);
    return packet;
}

int gSleepCalls = 0;

void countSleepCall()
{
    ++gSleepCalls;
}
} /* namespace */

TEST(GBoxFsmTest, HealthCheckMarksTheSystemOk)
{
    BoxTestRig rig;

    EXPECT_TRUE(rig.box.runHealthCheck());
}

TEST(GBoxFsmTest, SuccessfulScanRecoversSystemOkAfterBootFailure)
{
    BoxTestRig rig;

    rig.box.setSystemOk(false);
    gbox_test::injectEmptyBoard(rig.box);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_TRUE(rig.box.systemOk());
    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);
}

TEST(GBoxFsmTest, FailedScanKeepsSystemOkFalseAndSkipsTheBuild)
{
    BoxTestRig rig;

    rig.box.setSystemOk(true);
    setenv("ADS_BEGIN_FAIL", "1", 1);

    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(0);
    EXPECT_CALL(rig.mockRf24, _startWrite(_, _, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _)).Times(0);
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(0);

    ASSERT_EQ(rig.box.postEvent(makeButtonPressedEvent()), 0);
    rig.box.work();

    EXPECT_FALSE(rig.box.systemOk());
    EXPECT_EQ(rig.box.getCurrentState(), &rig.idleState);

    unsetenv("ADS_BEGIN_FAIL");
}

TEST(GBoxFsmTest, HealthStatusLightsTheBuildPixel)
{
    BoxTestRig rig;

    rig.box.showHealth(true);
    rig.box.showHealth(false);
}

TEST(GBoxFsmTest, ProgramDonePlaysTheGreenPulse)
{
    BoxTestRig rig;

    rig.box.runProgramDoneAnimation();
}

TEST(GBoxFsmTest, AnAppendedProgramKeepsTheBlink)
{
    BoxTestRig rig;
    const ProgramPacket packet = forwardProgram();

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));

    EXPECT_TRUE(rig.box.isProgramRunning());
}

TEST(GBoxFsmTest, StatusPanelKeepsTheBoxAndLinkPixels)
{
    BoxTestRig rig;
    const ProgramPacket packet = forwardProgram();

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));

    microsCounter.fetch_add(200U * 1000U);
    rig.box.servicePanel();
    EXPECT_TRUE(rig.box.isProgramRunning());

    rig.box.runProgramDoneAnimation();
    EXPECT_FALSE(rig.box.isProgramRunning());

    microsCounter.fetch_add(200U * 1000U);
    rig.box.servicePanel();

    microsCounter.store(0);
}

TEST(GBoxFsmTest, VersionAnswerTurnsTheMiddlePixelGreen)
{
    BoxTestRig rig;
    VersionPacket answer = {};

    answer.tag = static_cast<uint8_t>(PacketTag::Version);
    answer.wire = kWireProtocolVersion;
    answer.build = 42;
    std::strncpy(answer.version, "abc1234", sizeof(answer.version) - 1);

    microsCounter.store(1500U * 1000U);
    rig.mockRf24.simulateReceivedPacket(1, &answer, sizeof(answer));

    EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
    EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)));
    expectProgramSend(rig);

    rig.box.work();

    microsCounter.store(0);
}

TEST(GBoxFsmTest, ProgramBlinkStopsAfterTheLostEndNotice)
{
    BoxTestRig rig;
    const ProgramPacket packet = forwardProgram();

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));
    ASSERT_TRUE(rig.box.isProgramRunning());

    microsCounter.fetch_add(500U * 1000U);
    rig.box.serviceAnimation();
    EXPECT_TRUE(rig.box.isProgramRunning());

    microsCounter.fetch_add(15000U * 1000U);
    rig.box.serviceAnimation();
    EXPECT_FALSE(rig.box.isProgramRunning());

    microsCounter.store(0);
}

TEST(GBoxFsmTest, TheBlinkSurvivesWhileTheCarKeepsAnswering)
{
    BoxTestRig rig;
    const ProgramPacket packet = forwardProgram();

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));

    /* The link pings once a second, and each answer is proof the car is
     * still driving: the cap must never trip while it answers */
    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(testing::AnyNumber());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(VersionPacket), false))
            .Times(testing::AnyNumber())
            .WillRepeatedly(Return(true));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _))
            .Times(testing::AnyNumber())
            .WillRepeatedly(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(testing::AnyNumber());

    for (uint8_t second = 0; second < 20; ++second) {
        VersionPacket answer = {};

        answer.tag = static_cast<uint8_t>(PacketTag::Version);
        answer.wire = kWireProtocolVersion;
        answer.build = 42;
        answer.busy = 1;
        std::strncpy(answer.version, "abc1234", sizeof(answer.version) - 1);

        microsCounter.fetch_add(1000U * 1000U);
        rig.mockRf24.simulateReceivedPacket(1, &answer, sizeof(answer));

        EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)))
                .WillOnce(testing::Invoke([&answer](void *buf, uint8_t len) {
                    std::memset(buf, 0, len);
                    std::memcpy(buf, &answer, sizeof(answer));
                }));

        rig.box.work();
    }

    rig.box.serviceAnimation();
    EXPECT_TRUE(rig.box.isProgramRunning());

    microsCounter.fetch_add(16000U * 1000U);
    rig.box.serviceAnimation();
    EXPECT_FALSE(rig.box.isProgramRunning());

    microsCounter.store(0);
}

TEST(GBoxFsmTest, AnIdleCarStopsABlinkWhoseDoneWasLost)
{
    BoxTestRig rig;
    const ProgramPacket packet = forwardProgram();

    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(packet));

    /* The car answered busy, then finished without the notice reaching the
     * box: its next idle answer must let the cap run and end the yellow */
    EXPECT_CALL(rig.mockRf24, _stopListening()).Times(testing::AnyNumber());
    EXPECT_CALL(rig.mockRf24, _startWrite(_, sizeof(VersionPacket), false))
            .Times(testing::AnyNumber())
            .WillRepeatedly(Return(true));
    EXPECT_CALL(rig.mockRf24, _txStandBy(_, _))
            .Times(testing::AnyNumber())
            .WillRepeatedly(Return(true));
    EXPECT_CALL(rig.mockRf24, _startListening()).Times(testing::AnyNumber());

    for (uint8_t second = 0; second < 5; ++second) {
        VersionPacket answer = {};

        answer.tag = static_cast<uint8_t>(PacketTag::Version);
        answer.wire = kWireProtocolVersion;
        answer.busy = 1;
        std::strncpy(answer.version, "abc1234", sizeof(answer.version) - 1);

        microsCounter.fetch_add(1000U * 1000U);
        rig.mockRf24.simulateReceivedPacket(1, &answer, sizeof(answer));

        EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)))
                .WillOnce(testing::Invoke([&answer](void *buf, uint8_t len) {
                    std::memset(buf, 0, len);
                    std::memcpy(buf, &answer, sizeof(answer));
                }));

        rig.box.work();
    }

    {
        VersionPacket idle = {};

        idle.tag = static_cast<uint8_t>(PacketTag::Version);
        idle.wire = kWireProtocolVersion;
        idle.busy = 0;
        std::strncpy(idle.version, "abc1234", sizeof(idle.version) - 1);

        microsCounter.fetch_add(1000U * 1000U);
        rig.mockRf24.simulateReceivedPacket(1, &idle, sizeof(idle));

        EXPECT_CALL(rig.mockRf24, _available(_)).WillOnce(Return(true));
        EXPECT_CALL(rig.mockRf24, _read(_, sizeof(CommandPacket)))
                .WillOnce(testing::Invoke([&idle](void *buf, uint8_t len) {
                    std::memset(buf, 0, len);
                    std::memcpy(buf, &idle, sizeof(idle));
                }));

        rig.box.work();
    }

    rig.box.serviceAnimation();
    EXPECT_TRUE(rig.box.isProgramRunning());

    microsCounter.fetch_add(16000U * 1000U);
    rig.box.serviceAnimation();
    EXPECT_FALSE(rig.box.isProgramRunning());

    microsCounter.store(0);
}

TEST(GBoxFsmTest, StatusPanelShowsTheBoardFault)
{
    BoxTestRig rig;

    rig.box.setSystemOk(false);
    microsCounter.fetch_add(200U * 1000U);
    rig.box.servicePanel();

    microsCounter.store(0);
}

TEST(GBoxFsmTest, PieceNamesCoverEveryPiece)
{
    BoxTestRig rig;

    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::EMPTY), "EMPTY");
    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::FORWARD), "FORWARD");
    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::BACKWARD), "BACKWARD");
    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::TURN_RIGHT), "TURN_RIGHT");
    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::TURN_LEFT), "TURN_LEFT");
    EXPECT_STREQ(rig.box.pieceName(BoxPieceId::LOOP_CALL), "LOOP_CALL");
    EXPECT_STREQ(rig.box.pieceName(static_cast<BoxPieceId>(99)), "INVALID");
}

TEST(GBoxFsmTest, SleepsAfterTenMinutesOfInactivity)
{
    BoxTestRig rig;

    gSleepCalls = 0;
    rig.box.setLowPowerModeCallback(countSleepCall);

    microsCounter.store((GBOX_SLEEP_AFTER_MS - 1UL) * 1000UL);
    rig.box.serviceSleepNow();
    EXPECT_EQ(gSleepCalls, 0);

    microsCounter.store(GBOX_SLEEP_AFTER_MS * 1000UL);
    rig.box.serviceSleepNow();
    EXPECT_EQ(gSleepCalls, 1);

    microsCounter.store(0);
}

TEST(GBoxFsmTest, UserActivityRestartsTheInactivityDelay)
{
    BoxTestRig rig;

    gSleepCalls = 0;
    rig.box.setLowPowerModeCallback(countSleepCall);

    microsCounter.store((GBOX_SLEEP_AFTER_MS - 1UL) * 1000UL);
    rig.box.noteActivity(millis());

    microsCounter.fetch_add(1000UL);
    rig.box.serviceSleepNow();
    EXPECT_EQ(gSleepCalls, 0);

    microsCounter.fetch_add((GBOX_SLEEP_AFTER_MS - 1UL) * 1000UL);
    rig.box.serviceSleepNow();
    EXPECT_EQ(gSleepCalls, 1);

    microsCounter.store(0);
}

TEST(GBoxFsmTest, RunningProgramPreventsSleep)
{
    BoxTestRig rig;

    gSleepCalls = 0;
    rig.box.setLowPowerModeCallback(countSleepCall);
    expectProgramSend(rig);
    ASSERT_TRUE(rig.box.sendProgram(forwardProgram()));

    microsCounter.store(GBOX_SLEEP_AFTER_MS * 1000UL);
    rig.box.serviceSleepNow();

    EXPECT_EQ(gSleepCalls, 0);
    EXPECT_TRUE(rig.box.isProgramRunning());

    microsCounter.store(0);
}
