// Pure command-freshness logic for the actuator-side watchdog (no Gazebo or ROS dependency).
//
// Time is simulation time in integer nanoseconds, supplied by the caller once per simulation step. A valid input
// refreshes the deadline and is forwarded; when no valid input arrived for `timeout_ns`, a zero command is requested
// once and then every `zero_repeat_ns` while stale. A new valid input resumes forwarding (no latching). Simulation
// time that decreases (world reset) is treated as stale immediately. Inputs with non-finite values are rejected:
// they request a zero and do not refresh the deadline.
#ifndef RAR_GZ_WATCHDOG__COMMAND_WATCHDOG_HPP_
#define RAR_GZ_WATCHDOG__COMMAND_WATCHDOG_HPP_

#include <cstdint>
#include <limits>
#include <stdexcept>

namespace rar_gz_watchdog
{

enum class State { kStale, kActive };
enum class Action { kNone, kForward, kZero };
enum class Reason { kNone, kInput, kInitial, kTimeout, kRepeat, kClockReset, kInvalidInput };

struct Decision
{
  Action action;
  Reason reason;
};

inline const char * ToString(State s)
{
  return s == State::kActive ? "ACTIVE" : "STALE";
}

inline const char * ToString(Reason r)
{
  switch (r) {
    case Reason::kInput: return "input";
    case Reason::kInitial: return "initial";
    case Reason::kTimeout: return "timeout";
    case Reason::kRepeat: return "repeat";
    case Reason::kClockReset: return "clock_reset";
    case Reason::kInvalidInput: return "invalid_input";
    default: return "none";
  }
}

class CommandWatchdog
{
public:
  CommandWatchdog(int64_t timeout_ns, int64_t zero_repeat_ns)
  : timeout_ns_(timeout_ns), zero_repeat_ns_(zero_repeat_ns)
  {
    if (timeout_ns <= 0 || zero_repeat_ns <= 0) {
      throw std::invalid_argument("timeout and zero repeat period must be positive");
    }
  }

  // One simulation step. `has_input`: a command arrived since the previous step (only the latest counts);
  // `input_valid`: all of its values are finite.
  Decision Step(int64_t now_ns, bool has_input, bool input_valid)
  {
    Reason reset = Reason::kNone;
    if (started_ && now_ns < last_step_ns_) {
      // Simulation time went backwards: forget the old deadline, the robot must not keep a pre-reset command.
      ++clock_resets_;
      state_ = State::kStale;
      reset = Reason::kClockReset;
    }
    const bool first = !started_;
    started_ = true;
    last_step_ns_ = now_ns;

    if (has_input && input_valid) {
      ++inputs_;
      last_input_ns_ = now_ns;
      state_ = State::kActive;
      return {Action::kForward, Reason::kInput};
    }
    if (has_input) {
      ++invalid_inputs_;
      return Zero(now_ns, Reason::kInvalidInput);
    }
    if (reset != Reason::kNone) {
      return Zero(now_ns, reset);
    }
    if (first) {
      return Zero(now_ns, Reason::kInitial);
    }
    if (state_ == State::kActive && now_ns - last_input_ns_ >= timeout_ns_) {
      ++timeouts_;
      return Zero(now_ns, Reason::kTimeout);
    }
    if (state_ == State::kStale && (last_zero_ns_ == kNever || now_ns - last_zero_ns_ >= zero_repeat_ns_)) {
      return Zero(now_ns, Reason::kRepeat);
    }
    return {Action::kNone, Reason::kNone};
  }

  State state() const {return state_;}
  bool has_input() const {return last_input_ns_ != kNever;}
  int64_t last_input_ns() const {return last_input_ns_;}
  int64_t last_zero_ns() const {return last_zero_ns_;}
  int64_t timeout_ns() const {return timeout_ns_;}
  uint64_t inputs() const {return inputs_;}
  uint64_t timeouts() const {return timeouts_;}
  uint64_t invalid_inputs() const {return invalid_inputs_;}
  uint64_t clock_resets() const {return clock_resets_;}

private:
  static constexpr int64_t kNever = std::numeric_limits<int64_t>::min();

  Decision Zero(int64_t now_ns, Reason reason)
  {
    state_ = State::kStale;
    last_zero_ns_ = now_ns;
    return {Action::kZero, reason};
  }

  int64_t timeout_ns_;
  int64_t zero_repeat_ns_;
  State state_{State::kStale};
  bool started_{false};
  int64_t last_step_ns_{0};
  int64_t last_input_ns_{kNever};
  int64_t last_zero_ns_{kNever};
  uint64_t inputs_{0};
  uint64_t timeouts_{0};
  uint64_t invalid_inputs_{0};
  uint64_t clock_resets_{0};
};

}  // namespace rar_gz_watchdog

#endif  // RAR_GZ_WATCHDOG__COMMAND_WATCHDOG_HPP_
