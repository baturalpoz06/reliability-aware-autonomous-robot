#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <vector>

#include "rar_gz_watchdog/command_watchdog.hpp"

using rar_gz_watchdog::Action;
using rar_gz_watchdog::CommandWatchdog;
using rar_gz_watchdog::Reason;
using rar_gz_watchdog::State;

namespace
{
constexpr int64_t kMs = 1000000;
constexpr int64_t kStep = 3 * kMs;           // physics step of the tb3_sandbox world
constexpr int64_t kTimeout = 250 * kMs;
constexpr int64_t kRepeat = 100 * kMs;

// Steps from `from` (inclusive) to `to` (exclusive) without input; returns the decisions.
std::vector<std::pair<int64_t, rar_gz_watchdog::Decision>> Idle(CommandWatchdog & w, int64_t from, int64_t to)
{
  std::vector<std::pair<int64_t, rar_gz_watchdog::Decision>> out;
  for (int64_t t = from; t < to; t += kStep) {
    out.emplace_back(t, w.Step(t, false, false));
  }
  return out;
}
}  // namespace

TEST(CommandWatchdog, RejectsNonPositiveConfiguration)
{
  EXPECT_THROW(CommandWatchdog(0, kRepeat), std::invalid_argument);
  EXPECT_THROW(CommandWatchdog(kTimeout, -1), std::invalid_argument);
}

TEST(CommandWatchdog, FirstStepWithoutInputRequestsZero)
{
  CommandWatchdog w(kTimeout, kRepeat);
  auto d = w.Step(0, false, false);
  EXPECT_EQ(d.action, Action::kZero);
  EXPECT_EQ(d.reason, Reason::kInitial);
  EXPECT_EQ(w.state(), State::kStale);
  EXPECT_FALSE(w.has_input());
}

TEST(CommandWatchdog, ForwardsValidInputAndRefreshesDeadline)
{
  CommandWatchdog w(kTimeout, kRepeat);
  // 20 Hz input for 2 s: every input is forwarded and nothing times out.
  int64_t t = 0;
  for (; t < 2000 * kMs; t += kStep) {
    bool in = (t % (50 * kMs)) < kStep;
    auto d = w.Step(t, in, true);
    if (in) {
      EXPECT_EQ(d.action, Action::kForward);
    } else if (t > 0) {
      EXPECT_EQ(d.action, Action::kNone) << t;
    }
  }
  EXPECT_EQ(w.timeouts(), 0u);
  EXPECT_EQ(w.state(), State::kActive);
}

TEST(CommandWatchdog, TimesOutExactlyAtTheDeadlineAndOnlyOnce)
{
  CommandWatchdog w(kTimeout, kRepeat);
  const int64_t t_in = 30 * kStep;
  ASSERT_EQ(w.Step(t_in, true, true).action, Action::kForward);
  auto ds = Idle(w, t_in + kStep, t_in + 2000 * kMs);
  int64_t first_zero = -1;
  int timeouts = 0;
  for (auto & [t, d] : ds) {
    if (d.reason == Reason::kTimeout) {
      ++timeouts;
      first_zero = t;
    }
    if (t < t_in + kTimeout) {
      EXPECT_EQ(d.action, Action::kNone) << t;
    }
  }
  EXPECT_EQ(timeouts, 1);
  // first step at or after the deadline: within one physics step of the timeout
  EXPECT_GE(first_zero - t_in, kTimeout);
  EXPECT_LT(first_zero - t_in, kTimeout + kStep);
  EXPECT_EQ(w.timeouts(), 1u);
  EXPECT_EQ(w.state(), State::kStale);
}

TEST(CommandWatchdog, RepeatsZeroWhileStaleAndNeverForwardsWithoutInput)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(0, true, true);
  auto ds = Idle(w, kStep, 1300 * kMs);
  std::vector<int64_t> zeros;
  for (auto & [t, d] : ds) {
    EXPECT_NE(d.action, Action::kForward);
    if (d.action == Action::kZero) {
      zeros.push_back(t);
    }
  }
  ASSERT_GE(zeros.size(), 2u);
  for (size_t i = 1; i < zeros.size(); ++i) {
    EXPECT_GE(zeros[i] - zeros[i - 1], kRepeat);
    EXPECT_LT(zeros[i] - zeros[i - 1], kRepeat + kStep);
  }
}

TEST(CommandWatchdog, ResumesAfterTimeoutWithFreshInput)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(0, true, true);
  Idle(w, kStep, 600 * kMs);
  ASSERT_EQ(w.state(), State::kStale);
  auto d = w.Step(600 * kMs, true, true);
  EXPECT_EQ(d.action, Action::kForward);
  EXPECT_EQ(w.state(), State::kActive);
  Idle(w, 600 * kMs + kStep, 1200 * kMs);
  EXPECT_EQ(w.timeouts(), 2u);
}

TEST(CommandWatchdog, InvalidInputRequestsZeroAndDoesNotRefreshDeadline)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(0, true, true);
  auto d = w.Step(100 * kMs, true, false);
  EXPECT_EQ(d.action, Action::kZero);
  EXPECT_EQ(d.reason, Reason::kInvalidInput);
  EXPECT_EQ(w.last_input_ns(), 0);
  EXPECT_EQ(w.invalid_inputs(), 1u);
  EXPECT_EQ(w.state(), State::kStale);
  // A later valid input resumes.
  EXPECT_EQ(w.Step(103 * kMs, true, true).action, Action::kForward);
}

TEST(CommandWatchdog, ClockResetIsStaleImmediately)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(5000 * kMs, true, true);
  w.Step(5003 * kMs, false, false);
  auto d = w.Step(0, false, false);   // world reset: simulation time back to zero
  EXPECT_EQ(d.action, Action::kZero);
  EXPECT_EQ(d.reason, Reason::kClockReset);
  EXPECT_EQ(w.clock_resets(), 1u);
  EXPECT_EQ(w.state(), State::kStale);
  // No timeout is counted later for the pre-reset input, and the next valid input is forwarded.
  Idle(w, kStep, 1000 * kMs);
  EXPECT_EQ(w.timeouts(), 0u);
  EXPECT_EQ(w.Step(1000 * kMs, true, true).action, Action::kForward);
}

TEST(CommandWatchdog, ClockResetWithInputForwardsTheNewInput)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(5000 * kMs, true, true);
  auto d = w.Step(0, true, true);
  EXPECT_EQ(d.action, Action::kForward);
  EXPECT_EQ(w.clock_resets(), 1u);
  EXPECT_EQ(w.last_input_ns(), 0);
}

TEST(CommandWatchdog, PausedSimulationDoesNotAdvanceTheDeadline)
{
  // While Gazebo is paused simTime is constant: repeated steps at the same time never time out.
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(1000 * kMs, true, true);
  for (int i = 0; i < 10000; ++i) {
    EXPECT_EQ(w.Step(1000 * kMs, false, false).action, Action::kNone);
  }
  EXPECT_EQ(w.timeouts(), 0u);
  // After unpausing the remaining sim-time budget applies.
  EXPECT_EQ(w.Step(1000 * kMs + kTimeout, false, false).reason, Reason::kTimeout);
}

TEST(CommandWatchdog, LargeForwardJumpTimesOut)
{
  CommandWatchdog w(kTimeout, kRepeat);
  w.Step(0, true, true);
  EXPECT_EQ(w.Step(3600LL * 1000 * kMs, false, false).reason, Reason::kTimeout);
}
