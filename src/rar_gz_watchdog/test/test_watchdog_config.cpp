// Unit tests for watchdog_config.hpp (Task 6.7): every rule of results/task6_7/PREREGISTRATION.md §3.
#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "rar_gz_watchdog/watchdog_config.hpp"

using rar_gz_watchdog::ConfigResult;
using rar_gz_watchdog::ParseStrictDouble;
using rar_gz_watchdog::RawElements;
using rar_gz_watchdog::ValidateConfig;

namespace
{
// The configuration in models/turtlebot3_waffle_rar.sdf.xacro (namespace empty).
RawElements Model()
{
  return {{"input_topic", {"/cmd_vel"}}, {"output_topic", {"/cmd_vel_guarded"}},
    {"status_topic", {"/cmd_vel_watchdog/status"}}, {"timeout", {"0.25"}}, {"zero_repeat_period", {"0.1"}},
    {"status_period", {"0.5"}}};
}

RawElements With(const std::string & key, const std::string & value)
{
  RawElements e = Model();
  e[key] = {value};
  return e;
}

RawElements Without(const std::string & key)
{
  RawElements e = Model();
  e.erase(key);
  return e;
}

std::string Errors(const ConfigResult & r)
{
  std::string s;
  for (const auto & x : r.errors) {
    s += x + " | ";
  }
  return s;
}
}  // namespace

TEST(ParseStrictDouble, AcceptsPlainDecimalForms)
{
  double v = 0.0;
  for (const char * t : {"0.25", " 0.25 ", "\n0.25\t", "+0.25", ".25", "2.5e-1", "25E-2", "1"}) {
    EXPECT_TRUE(ParseStrictDouble(t, v)) << t;
  }
  ASSERT_TRUE(ParseStrictDouble("2.5e-1", v));
  EXPECT_DOUBLE_EQ(v, 0.25);
}

TEST(ParseStrictDouble, RejectsMalformedText)
{
  double v = 0.0;
  for (const char * t : {"", "   ", "0.25s", "0.25 s", "abc", "0x1p-2", "1,5", "--1", "+-1", "++1", "+", "0.2.5",
      "1e", "e3", "1e400", "0.25 0.25"})
  {
    EXPECT_FALSE(ParseStrictDouble(t, v)) << "'" << t << "'";
  }
}

TEST(ValidateConfig, AcceptsTheModelConfigurationUnchanged)
{
  const ConfigResult r = ValidateConfig(Model());
  ASSERT_TRUE(r.ok) << Errors(r);
  EXPECT_EQ(r.config.input_topic, "/cmd_vel");
  EXPECT_EQ(r.config.output_topic, "/cmd_vel_guarded");
  EXPECT_EQ(r.config.status_topic, "/cmd_vel_watchdog/status");
  EXPECT_EQ(r.config.timeout_ns, 250000000);
  EXPECT_EQ(r.config.zero_repeat_ns, 100000000);
  EXPECT_EQ(r.config.status_period_ns, 500000000);
}

TEST(ValidateConfig, TimeoutBoundsAreInclusive)
{
  for (const char * t : {"0.01", "0.5"}) {
    RawElements e = With("timeout", t);
    e["zero_repeat_period"] = {"0.01"};
    EXPECT_TRUE(ValidateConfig(e).ok) << t << ": " << Errors(ValidateConfig(e));
  }
  EXPECT_EQ(ValidateConfig(With("timeout", "0.5")).config.timeout_ns, 500000000);
}

TEST(ValidateConfig, RejectsTimeoutOutsideBoundsOrNotFinite)
{
  for (const char * t : {"0", "0.0", "-0", "-1", "-0.25", "0.0099", "1e-12", "0.5001", "0.75", "1", "10", "1e9",
      "1e300", "nan", "NaN", "inf", "-inf", "infinity"})
  {
    const ConfigResult r = ValidateConfig(With("timeout", t));
    EXPECT_FALSE(r.ok) << "timeout '" << t << "' accepted";
  }
}

TEST(ValidateConfig, RejectsMalformedTimeoutWithoutSubstitutingADefault)
{
  for (const char * t : {"0.25s", "abc", "", " ", "0.25 0.25", "1,5"}) {
    const ConfigResult r = ValidateConfig(With("timeout", t));
    EXPECT_FALSE(r.ok) << "timeout '" << t << "' accepted";
    EXPECT_EQ(r.config.timeout_ns, 0) << "a default was substituted for '" << t << "'";
  }
}

TEST(ValidateConfig, TimeoutAndOutputTopicAreRequired)
{
  EXPECT_FALSE(ValidateConfig(Without("timeout")).ok);
  EXPECT_FALSE(ValidateConfig(Without("output_topic")).ok);
  EXPECT_FALSE(ValidateConfig(RawElements{}).ok);
}

TEST(ValidateConfig, OptionalParametersUseDefaultsOnlyWhenAbsent)
{
  RawElements e = {{"output_topic", {"/cmd_vel_guarded"}}, {"timeout", {"0.25"}}};
  const ConfigResult r = ValidateConfig(e);
  ASSERT_TRUE(r.ok) << Errors(r);
  EXPECT_EQ(r.config.input_topic, "/cmd_vel");
  EXPECT_EQ(r.config.status_topic, "/cmd_vel_watchdog/status");
  EXPECT_EQ(r.config.zero_repeat_ns, 100000000);
  EXPECT_EQ(r.config.status_period_ns, 500000000);
  EXPECT_FALSE(ValidateConfig(With("zero_repeat_period", "")).ok);   // present but empty: not the default
  EXPECT_FALSE(ValidateConfig(With("status_period", "fast")).ok);
}

TEST(ValidateConfig, ZeroRepeatPeriodBounds)
{
  EXPECT_TRUE(ValidateConfig(With("zero_repeat_period", "0.25")).ok);   // = timeout
  EXPECT_TRUE(ValidateConfig(With("zero_repeat_period", "0.01")).ok);
  for (const char * t : {"0.2501", "0.5", "0", "-0.1", "0.0099", "nan", "inf"}) {
    EXPECT_FALSE(ValidateConfig(With("zero_repeat_period", t)).ok) << t;
  }
  RawElements bad = With("timeout", "1e9");   // invalid timeout: repeat still checked against the maximum
  bad["zero_repeat_period"] = {"0.6"};
  EXPECT_EQ(ValidateConfig(bad).errors.size(), 2u) << Errors(ValidateConfig(bad));
}

TEST(ValidateConfig, DefaultRepeatPeriodMustAlsoFitTheTimeout)
{
  RawElements e = Without("zero_repeat_period");
  e["timeout"] = {"0.05"};
  EXPECT_FALSE(ValidateConfig(e).ok) << "default 0.1 s repeat accepted for a 0.05 s timeout";
  e["zero_repeat_period"] = {"0.05"};
  EXPECT_TRUE(ValidateConfig(e).ok) << Errors(ValidateConfig(e));
  RawElements d = Without("zero_repeat_period");
  d["timeout"] = {"0.1"};
  EXPECT_TRUE(ValidateConfig(d).ok) << Errors(ValidateConfig(d));
}

TEST(ValidateConfig, StatusPeriodBounds)
{
  EXPECT_TRUE(ValidateConfig(With("status_period", "10")).ok);
  for (const char * t : {"10.01", "0", "-1", "inf", "nan"}) {
    EXPECT_FALSE(ValidateConfig(With("status_period", t)).ok) << t;
  }
}

TEST(ValidateConfig, RejectsDuplicateAndUnknownElements)
{
  RawElements dup = Model();
  dup["timeout"] = {"0.25", "0.25"};
  EXPECT_FALSE(ValidateConfig(dup).ok);
  RawElements typo = Without("timeout");
  typo["timout"] = {"0.25"};
  const ConfigResult r = ValidateConfig(typo);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.errors.size(), 2u) << Errors(r);   // unknown <timout>, and <timeout> missing
}

TEST(ValidateConfig, TopicsMustBeValidAndPairwiseDifferent)
{
  EXPECT_FALSE(ValidateConfig(With("output_topic", "/cmd_vel")).ok);
  EXPECT_FALSE(ValidateConfig(With("status_topic", "/cmd_vel_guarded")).ok);
  EXPECT_FALSE(ValidateConfig(With("input_topic", "/cmd_vel_watchdog/status")).ok);
  EXPECT_FALSE(ValidateConfig(With("output_topic", "")).ok);
  // The plugin passes CanonicalGzTopic (tested against gz-transport in test_gz_topic.cpp); an invalid topic maps to "".
  auto reject_spaces = [](const std::string & t) {return t.find(' ') == std::string::npos ? t : std::string();};
  EXPECT_FALSE(ValidateConfig(With("output_topic", "/cmd vel"), reject_spaces).ok);
  EXPECT_TRUE(ValidateConfig(Model(), reject_spaces).ok);
}

TEST(ValidateConfig, ReportsEveryViolation)
{
  RawElements e = With("timeout", "abc");
  e["status_period"] = {"-1"};
  e["output_topic"] = {"/cmd_vel"};
  EXPECT_EQ(ValidateConfig(e).errors.size(), 3u) << Errors(ValidateConfig(e));
}
