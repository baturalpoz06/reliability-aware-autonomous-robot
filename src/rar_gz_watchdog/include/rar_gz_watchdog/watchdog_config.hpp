// Pure configuration parsing and validation for the CmdVelWatchdog system (no Gazebo or ROS dependency; Task 6.7).
//
// Input: the plugin's child elements as name -> raw texts (one entry per occurrence). Every violation is collected;
// the configuration is usable only if there is none. An explicitly given but invalid value is never replaced by a
// default. Bounds and their basis: results/task6_7/PREREGISTRATION.md §2.
#ifndef RAR_GZ_WATCHDOG__WATCHDOG_CONFIG_HPP_
#define RAR_GZ_WATCHDOG__WATCHDOG_CONFIG_HPP_

#include <charconv>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <system_error>
#include <vector>

namespace rar_gz_watchdog
{

constexpr double kTimeoutMinS = 0.01;       // resolution guard: >= 3 physics steps of 3 ms, never rounds to 0 ns
constexpr double kTimeoutMaxS = 0.5;        // <= the velocity smoother's 0.5 s freshness timeout (layering)
constexpr double kPeriodMinS = 0.01;        // zero_repeat_period and status_period
constexpr double kStatusPeriodMaxS = 10.0;  // diagnostics only

constexpr const char * kDefaultInputTopic = "/cmd_vel";
constexpr const char * kDefaultStatusTopic = "/cmd_vel_watchdog/status";
constexpr double kDefaultZeroRepeatS = 0.1;
constexpr double kDefaultStatusPeriodS = 0.5;

struct WatchdogConfig
{
  std::string input_topic;
  std::string output_topic;
  std::string status_topic;
  double timeout_s{0.0};
  double zero_repeat_s{0.0};
  double status_period_s{0.0};
  int64_t timeout_ns{0};
  int64_t zero_repeat_ns{0};
  int64_t status_period_ns{0};
};

struct ConfigResult
{
  bool ok{false};
  WatchdogConfig config;
  std::vector<std::string> errors;
};

using RawElements = std::map<std::string, std::vector<std::string>>;
// Maps a trimmed topic to its canonical form, or "" if invalid (the plugin passes CanonicalGzTopic, gz_topic.hpp).
using TopicNormalizer = std::function<std::string(const std::string &)>;

inline std::string Trim(const std::string & s)
{
  const char * ws = " \t\n\r\f\v";
  const auto b = s.find_first_not_of(ws);
  if (b == std::string::npos) {
    return "";
  }
  return s.substr(b, s.find_last_not_of(ws) - b + 1);
}

// Strict, locale-independent decimal: surrounding whitespace allowed, otherwise the whole text must be one number
// ("0.25", "+0.25", ".25", "2.5e-1"). Rejects "", "0.25s", "abc", "0x1p-2", "1,5", "--1", out-of-range values.
// Accepts the words inf / nan: they are numbers here and are rejected by the range checks.
inline bool ParseStrictDouble(const std::string & text, double & out)
{
  const std::string t = Trim(text);
  const char * first = t.data();
  const char * last = t.data() + t.size();
  if (first != last && *first == '+') {
    ++first;
    if (first == last || *first == '+' || *first == '-') {
      return false;
    }
  }
  if (first == last) {
    return false;
  }
  double v = 0.0;
  const auto r = std::from_chars(first, last, v, std::chars_format::general);
  if (r.ec != std::errc() || r.ptr != last) {
    return false;
  }
  out = v;
  return true;
}

inline int64_t SecondsToNs(double s)
{
  return static_cast<int64_t>(std::llround(s * 1e9));
}

inline ConfigResult ValidateConfig(
  const RawElements & elements,
  const TopicNormalizer & normalize = [](const std::string & s) {return s;})
{
  static const char * const kKnown[] = {"input_topic", "output_topic", "status_topic", "timeout",
    "zero_repeat_period", "status_period"};
  ConfigResult r;
  auto & e = r.errors;
  for (const auto & kv : elements) {
    bool known = false;
    for (const char * k : kKnown) {
      known = known || kv.first == k;
    }
    if (!known) {
      e.push_back("unknown element <" + kv.first + ">");
    } else if (kv.second.size() != 1) {
      e.push_back("<" + kv.first + "> given " + std::to_string(kv.second.size()) + " times");
    }
  }
  auto raw = [&elements](const char * name) -> const std::string * {
      const auto it = elements.find(name);
      return it == elements.end() || it->second.empty() ? nullptr : &it->second.front();
    };
  auto topic = [&](const char * name, const char * fallback, std::string & out) {
      const std::string * v = raw(name);
      if (v == nullptr && fallback == nullptr) {
        e.push_back("<" + std::string(name) + "> is required");
        return;
      }
      out = normalize(v == nullptr ? std::string(fallback) : Trim(*v));
      if (out.empty()) {
        e.push_back("<" + std::string(name) + "> '" + (v ? *v : std::string(fallback)) + "' is not a valid topic");
      }
    };
  // Returns true if a number within [lo, hi] was obtained: given, or (optional parameters only) the default, which
  // must satisfy the same bounds (e.g. the 0.1 s default repeat is rejected for a timeout below 0.1 s).
  auto number = [&](const char * name, const double * fallback, double lo, double hi, double & out) {
      const std::string * v = raw(name);
      std::string shown;
      if (v == nullptr) {
        if (fallback == nullptr) {
          e.push_back("<" + std::string(name) + "> is required");
          return false;
        }
        out = *fallback;
        std::ostringstream d;
        d << "default " << out;
        shown = d.str();
      } else if (!ParseStrictDouble(*v, out)) {
        e.push_back("<" + std::string(name) + "> '" + *v + "' is not a number");
        return false;
      } else {
        shown = "'" + *v + "'";
      }
      if (!std::isfinite(out) || out < lo || out > hi) {
        std::ostringstream s;
        s << "<" << name << "> " << shown << " is outside [" << lo << ", " << hi << "] s";
        e.push_back(s.str());
        return false;
      }
      return true;
    };

  WatchdogConfig & c = r.config;
  topic("input_topic", kDefaultInputTopic, c.input_topic);
  topic("output_topic", nullptr, c.output_topic);
  topic("status_topic", kDefaultStatusTopic, c.status_topic);
  const bool timeout_ok = number("timeout", nullptr, kTimeoutMinS, kTimeoutMaxS, c.timeout_s);
  // A lost zero must be re-sent within one more timeout: repeat <= timeout (or <= the maximum if timeout is invalid).
  number("zero_repeat_period", &kDefaultZeroRepeatS, kPeriodMinS, timeout_ok ? c.timeout_s : kTimeoutMaxS,
    c.zero_repeat_s);
  number("status_period", &kDefaultStatusPeriodS, kPeriodMinS, kStatusPeriodMaxS, c.status_period_s);
  if (!c.input_topic.empty() && !c.output_topic.empty() && !c.status_topic.empty() &&
    (c.input_topic == c.output_topic || c.output_topic == c.status_topic || c.input_topic == c.status_topic))
  {
    e.push_back("input, output and status topics must be pairwise different");
  }
  r.ok = e.empty();
  if (r.ok) {
    c.timeout_ns = SecondsToNs(c.timeout_s);
    c.zero_repeat_ns = SecondsToNs(c.zero_repeat_s);
    c.status_period_ns = SecondsToNs(c.status_period_s);
  }
  return r;
}

}  // namespace rar_gz_watchdog

#endif  // RAR_GZ_WATCHDOG__WATCHDOG_CONFIG_HPP_
