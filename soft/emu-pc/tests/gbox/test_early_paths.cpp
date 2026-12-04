/* Box entry point that does not need a strip or a live sensor: the health
 * answer is compiled as a plain true on the host. It lives in its own file so
 * the state-machine tests keep their history. */

#include "Context.h"
#include "GBox.h"
#include "IdleState.h"
#include "ProcessingState.h"
#include "RadioController.h"
#include "board_presets.h"
#include "config_radio.h"
#include "mock_RF24.h"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

using testing::_;
using testing::Return;
using testing::StrictMock;

namespace
{
class EarlyGBox : public GBox {
public:
    explicit EarlyGBox(Context &ctx)
            : GBox(ctx)
    {
    }

protected:
    void delayMs(int) const override
    {
    }
};

struct EarlyBoxRig {
    EventQueue eventQueue;
    TimeredEventQueue timeredEventQueue;
    IdleState idleState;
    ProcessingState processingState;
    StrictMock<MockRF24> mockRf24{ 10000000 };
    RadioController radioController;
    Context ctx;
    EarlyGBox box;

    EarlyBoxRig()
            : radioController(mockRf24, &eventQueue, gcar_pipe_name, gbox_pipe_name)
            , ctx{ &eventQueue, &timeredEventQueue, &radioController, &idleState, &processingState }
            , box(ctx)
    {
        EXPECT_CALL(mockRf24, _available(_)).WillRepeatedly(Return(false));
        box.setLowPowerModeCallback([]() {});
        box.init(StateId::IDLE);
    }
};
} /* namespace */

TEST(EarlyGBoxTest, HealthCheckPassesOnTheHost)
{
    EarlyBoxRig rig;

    EXPECT_TRUE(rig.box.runHealthCheck());
}

TEST(EarlyGBoxTest, ProgramDoneAnimationRunsToTheEnd)
{
    EarlyBoxRig rig;

    rig.box.runProgramDoneAnimation();
}
