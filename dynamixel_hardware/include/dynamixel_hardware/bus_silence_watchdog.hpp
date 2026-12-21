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

#ifndef DYNAMIXEL_HARDWARE__BUS_SILENCE_WATCHDOG_HPP_
#define DYNAMIXEL_HARDWARE__BUS_SILENCE_WATCHDOG_HPP_

#include <chrono>

namespace dynamixel_hardware
{

// Notices when no motor on the Dynamixel bus has answered for `timeout`
// (arm power off, bus cable unplugged). The caller reports every answer with
// answered() and asks check() once per read cycle. Time is passed in, so the
// logic can be tested without a bus.
class BusSilenceWatchdog
{
public:
  using Clock = std::chrono::steady_clock;
  using Seconds = std::chrono::duration<double>;

  struct Status
  {
    bool silent{false};      // no answer for at least `timeout`
    bool log{false};         // log now: first time silent, then at most once per log interval
    double silent_for{0.0};  // seconds since the last answer
  };

  // timeout <= 0 switches the watchdog off.
  explicit BusSilenceWatchdog(
    Seconds timeout = Seconds(2.0), Seconds log_interval = Seconds(60.0))
  : timeout_(timeout), log_interval_(log_interval)
  {
  }

  void set_timeout(Seconds timeout) {timeout_ = timeout;}
  Seconds timeout() const {return timeout_;}
  bool enabled() const {return timeout_.count() > 0.0;}

  // Start counting from `now`, e.g. on activation.
  void reset(Clock::time_point now)
  {
    last_answer_ = now;
    tripped_ = false;
  }

  // At least one motor answered.
  void answered(Clock::time_point now)
  {
    last_answer_ = now;
    tripped_ = false;
  }

  // True once check() has reported the bus silent and no motor has answered since.
  bool tripped() const {return tripped_;}

  Status check(Clock::time_point now)
  {
    Status status;
    status.silent_for = std::chrono::duration_cast<Seconds>(now - last_answer_).count();
    if (!enabled() || status.silent_for < timeout_.count()) {
      return status;
    }
    status.silent = true;
    if (!tripped_ || now - last_log_ >= log_interval_) {
      status.log = true;
      last_log_ = now;
    }
    tripped_ = true;
    return status;
  }

private:
  Seconds timeout_;
  Seconds log_interval_;
  Clock::time_point last_answer_{Clock::now()};
  Clock::time_point last_log_{};
  bool tripped_{false};
};

}  // namespace dynamixel_hardware

#endif  // DYNAMIXEL_HARDWARE__BUS_SILENCE_WATCHDOG_HPP_
