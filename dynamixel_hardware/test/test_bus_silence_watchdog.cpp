// Copyright 2026 Team Dynamics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>

#include "dynamixel_hardware/bus_silence_watchdog.hpp"

using dynamixel_hardware::BusSilenceWatchdog;
using std::chrono::milliseconds;
using std::chrono::seconds;

class BusSilenceWatchdogTest : public ::testing::Test
{
protected:
  BusSilenceWatchdog::Clock::time_point t0_{BusSilenceWatchdog::Clock::now()};
  BusSilenceWatchdog watchdog_{BusSilenceWatchdog::Seconds(2.0), BusSilenceWatchdog::Seconds(60.0)};

  void SetUp() override {watchdog_.reset(t0_);}
};

TEST_F(BusSilenceWatchdogTest, AnsweringBusIsNeverSilent)
{
  for (int i = 1; i <= 1000; i++) {
    const auto now = t0_ + milliseconds(10 * i);
    watchdog_.answered(now);
    EXPECT_FALSE(watchdog_.check(now).silent);
  }
  EXPECT_FALSE(watchdog_.tripped());
}

TEST_F(BusSilenceWatchdogTest, ShortGapBelowTimeoutIsNotSilent)
{
  const auto status = watchdog_.check(t0_ + milliseconds(1999));
  EXPECT_FALSE(status.silent);
  EXPECT_FALSE(status.log);
  EXPECT_FALSE(watchdog_.tripped());
}

TEST_F(BusSilenceWatchdogTest, SilentAfterTimeoutLogsOnce)
{
  auto status = watchdog_.check(t0_ + seconds(2));
  EXPECT_TRUE(status.silent);
  EXPECT_TRUE(status.log);
  EXPECT_NEAR(status.silent_for, 2.0, 1e-9);
  EXPECT_TRUE(watchdog_.tripped());

  // 100 Hz for the rest of the minute: still silent, no further log line.
  int logs = 0;
  for (int i = 1; i < 5800; i++) {
    status = watchdog_.check(t0_ + seconds(2) + milliseconds(10 * i));
    EXPECT_TRUE(status.silent);
    logs += status.log ? 1 : 0;
  }
  EXPECT_EQ(logs, 0);
}

TEST_F(BusSilenceWatchdogTest, LogsAtMostOncePerMinuteWhileSilent)
{
  int logs = 0;
  // 66 hours at 1 Hz, as in the bench incident of 2026-12-18.
  for (int s = 0; s <= 66 * 3600; s++) {
    logs += watchdog_.check(t0_ + seconds(s)).log ? 1 : 0;
  }
  // First line at 2 s, then one per minute.
  EXPECT_EQ(logs, 1 + (66 * 3600 - 2) / 60);
}

TEST_F(BusSilenceWatchdogTest, AnswerClearsTripAndRestartsTimeout)
{
  ASSERT_TRUE(watchdog_.check(t0_ + seconds(3)).silent);
  watchdog_.answered(t0_ + seconds(4));
  EXPECT_FALSE(watchdog_.tripped());
  EXPECT_FALSE(watchdog_.check(t0_ + seconds(5)).silent);
  // Silent again later: logs at once, does not wait for the minute.
  const auto status = watchdog_.check(t0_ + seconds(6));
  EXPECT_TRUE(status.silent);
  EXPECT_TRUE(status.log);
}

TEST_F(BusSilenceWatchdogTest, ResetOnActivateStartsFresh)
{
  ASSERT_TRUE(watchdog_.check(t0_ + seconds(10)).silent);
  watchdog_.reset(t0_ + seconds(20));
  EXPECT_FALSE(watchdog_.tripped());
  EXPECT_FALSE(watchdog_.check(t0_ + seconds(21)).silent);
  EXPECT_TRUE(watchdog_.check(t0_ + seconds(22)).silent);
}

TEST(BusSilenceWatchdog, ZeroOrNegativeTimeoutDisables)
{
  const auto t0 = BusSilenceWatchdog::Clock::now();
  for (double timeout : {0.0, -1.0}) {
    BusSilenceWatchdog watchdog{BusSilenceWatchdog::Seconds(timeout)};
    watchdog.reset(t0);
    EXPECT_FALSE(watchdog.enabled());
    EXPECT_FALSE(watchdog.check(t0 + std::chrono::hours(66)).silent);
    EXPECT_FALSE(watchdog.tripped());
  }
}

TEST(BusSilenceWatchdog, DefaultTimeoutIsTwoSeconds)
{
  BusSilenceWatchdog watchdog;
  EXPECT_DOUBLE_EQ(watchdog.timeout().count(), 2.0);
}
