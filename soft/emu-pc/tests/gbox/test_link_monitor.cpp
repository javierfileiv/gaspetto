#include "LinkMonitor.h"

#include <gtest/gtest.h>

namespace
{
/* The real loop calls service() every few milliseconds, so a test that jumps
 * seconds ahead would look like a blocking animation by design. Step the clock
 * to reproduce the loop */
void serviceInSteps(LinkMonitor &link, uint32_t fromMs, uint32_t toMs)
{
    for (uint32_t now = fromMs; now <= toMs; now += 100U) {
        link.service(now);
    }
}
} /* namespace */

TEST(LinkMonitorTest, StartsUnknownAndPingsOncePerPeriod)
{
    LinkMonitor link;

    EXPECT_EQ(link.state(), LinkMonitor::State::Unknown);
    /* One ping per period, the first after 1.5 s */
    EXPECT_FALSE(link.service(0));
    EXPECT_FALSE(link.service(500));
    EXPECT_FALSE(link.service(1000));
    EXPECT_TRUE(link.service(1500));
    EXPECT_FALSE(link.service(2000));
    EXPECT_TRUE(link.service(3000));
}

TEST(LinkMonitorTest, AnAnswerMakesTheLinkAlive)
{
    LinkMonitor link;

    link.service(0);
    link.noteAnswer(12);

    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);
    EXPECT_EQ(link.lastAnswerMs(), 12U);
}

TEST(LinkMonitorTest, UnknownLinkStaysUnknownUntilAnAnswer)
{
    LinkMonitor link;

    link.service(0);
    serviceInSteps(link, 100, 10000);
    EXPECT_EQ(link.state(), LinkMonitor::State::Unknown);

    link.noteAnswer(10100);
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);
}

TEST(LinkMonitorTest, AnUnansweredAlivePingRetriesUntilAnswered)
{
    LinkMonitor link;

    link.service(0);
    link.noteAnswer(10);
    EXPECT_TRUE(link.service(1500));
    EXPECT_FALSE(link.service(1700));
    EXPECT_TRUE(link.service(1800));
    EXPECT_TRUE(link.service(2100));

    link.noteAnswer(2110);
    EXPECT_FALSE(link.service(2300));
    EXPECT_FALSE(link.service(3599));
    EXPECT_TRUE(link.service(3600));
}

TEST(LinkMonitorTest, UnknownAndLostLinksDoNotRetryFaster)
{
    LinkMonitor link;

    /* Unknown keeps the normal period */
    EXPECT_FALSE(link.service(0));
    EXPECT_TRUE(link.service(1500));
    EXPECT_FALSE(link.service(1800));
    EXPECT_TRUE(link.service(3000));

    /* Lost also keeps the normal period */
    link.noteAnswer(3010);
    serviceInSteps(link, 3100, 7100);
    ASSERT_EQ(link.state(), LinkMonitor::State::Lost);
    const uint32_t lastPing = 6900;
    EXPECT_FALSE(link.service(lastPing + 300));
    EXPECT_TRUE(link.service(lastPing + 1500));
}

TEST(LinkMonitorTest, OneMissedAnswerIsNotEnoughToCallItLost)
{
    LinkMonitor link;

    link.service(0);
    link.noteAnswer(10);
    serviceInSteps(link, 100, 3900);
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);

    /* 4000 ms after the last answer: exactly the window, so it is lost */
    serviceInSteps(link, 4000, 4100);
    EXPECT_EQ(link.state(), LinkMonitor::State::Lost);
}

TEST(LinkMonitorTest, AnAnswerBringsALostLinkBack)
{
    LinkMonitor link;

    link.service(0);
    link.noteAnswer(10);
    serviceInSteps(link, 100, 4100);
    ASSERT_EQ(link.state(), LinkMonitor::State::Lost);

    link.noteAnswer(4200);
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);

    /* The answer resets the window, so the link stays alive for another one */
    serviceInSteps(link, 4300, 8100);
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);
}

TEST(LinkMonitorTest, LostLinkKeepsPinging)
{
    LinkMonitor link;
    bool pinged = false;

    link.service(0);
    link.noteAnswer(10);
    serviceInSteps(link, 100, 4100);
    ASSERT_EQ(link.state(), LinkMonitor::State::Lost);

    for (uint32_t now = 4200; now <= 6000; now += 100U) {
        if (link.service(now)) {
            pinged = true;
        }
    }

    EXPECT_TRUE(pinged);
    EXPECT_EQ(link.state(), LinkMonitor::State::Lost);
}

TEST(LinkMonitorTest, ABlockingAnimationIsNotALinkLoss)
{
    LinkMonitor link;

    link.service(0);
    link.noteAnswer(10);

    /* Five seconds go by inside a blocking animation: the window restarts and
     * the ping that is due goes out instead of the link being called lost */
    EXPECT_TRUE(link.service(5100));
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);

    serviceInSteps(link, 5200, 9000);
    EXPECT_EQ(link.state(), LinkMonitor::State::Alive);

    serviceInSteps(link, 9100, 9100);
    EXPECT_EQ(link.state(), LinkMonitor::State::Lost);
}
