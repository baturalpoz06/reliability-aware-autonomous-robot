// Topic canonicalisation against the installed gz-transport (Task 6.7), and the configuration check that uses it.
#include <gtest/gtest.h>

#include <string>

#include "rar_gz_watchdog/gz_topic.hpp"
#include "rar_gz_watchdog/watchdog_config.hpp"

using rar_gz_watchdog::CanonicalGzTopic;
using rar_gz_watchdog::RawElements;
using rar_gz_watchdog::ValidateConfig;

TEST(CanonicalGzTopic, EquivalentSpellingsMapToOneName)
{
  EXPECT_EQ(CanonicalGzTopic("/cmd_vel"), "/cmd_vel");
  EXPECT_EQ(CanonicalGzTopic("cmd_vel"), "/cmd_vel");
  EXPECT_EQ(CanonicalGzTopic("/cmd_vel/"), "/cmd_vel");
  EXPECT_EQ(CanonicalGzTopic("/cmd_vel_watchdog/status"), "/cmd_vel_watchdog/status");
}

TEST(CanonicalGzTopic, InvalidNamesAreRejectedNotRepaired)
{
  for (const char * t : {"", "/", "//cmd_vel", "/a//b", "/cmd vel", " /cmd_vel", "/cmd_vel\n", "\t/x", "~/cmd_vel",
      "/cmd@vel", "/cmd:=vel", "@/cmd_vel"})
  {
    EXPECT_EQ(CanonicalGzTopic(t), "") << "'" << t << "'";
  }
}

namespace
{
RawElements Model()
{
  return {{"input_topic", {"/cmd_vel"}}, {"output_topic", {"/cmd_vel_guarded"}},
    {"status_topic", {"/cmd_vel_watchdog/status"}}, {"timeout", {"0.25"}}, {"zero_repeat_period", {"0.1"}},
    {"status_period", {"0.5"}}};
}
}  // namespace

TEST(ValidateConfigWithGzTopics, ModelConfigurationIsAccepted)
{
  EXPECT_TRUE(ValidateConfig(Model(), CanonicalGzTopic).ok);
}

TEST(ValidateConfigWithGzTopics, SpellingsOfTheSameTopicAreNotDistinct)
{
  // Would make the watchdog subscribe to its own output: every forwarded command would refresh its own deadline.
  for (const char * in : {"cmd_vel_guarded", "/cmd_vel_guarded/"}) {
    RawElements e = Model();
    e["input_topic"] = {in};
    EXPECT_FALSE(ValidateConfig(e, CanonicalGzTopic).ok) << in;
  }
  RawElements s = Model();
  s["status_topic"] = {"cmd_vel_guarded"};
  EXPECT_FALSE(ValidateConfig(s, CanonicalGzTopic).ok);
}

TEST(ValidateConfigWithGzTopics, RepairableButInvalidTopicsAreRejected)
{
  for (const char * out : {"/cmd vel_guarded", "//cmd_vel_guarded", "/cmd@vel_guarded"}) {
    RawElements e = Model();
    e["output_topic"] = {out};
    EXPECT_FALSE(ValidateConfig(e, CanonicalGzTopic).ok) << out;
  }
}
