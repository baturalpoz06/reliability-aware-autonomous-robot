// Canonical gz-transport topic names for the watchdog configuration check (Task 6.7).
//
// gz-transport treats "cmd_vel", "/cmd_vel" and "/cmd_vel/" as the same topic, and TopicUtils::AsValidTopic *repairs*
// invalid names ("/cmd vel" -> "/cmd_vel", "//cmd_vel" -> "cmd_vel"), so neither raw strings nor repaired strings can
// be compared. This rejects instead of repairing, then returns the fully qualified topic without partition prefix
// (measured on gz-transport 13: FullyQualifiedName("", "", "cmd_vel/") = "@@/cmd_vel" -> "/cmd_vel").
#ifndef RAR_GZ_WATCHDOG__GZ_TOPIC_HPP_
#define RAR_GZ_WATCHDOG__GZ_TOPIC_HPP_

#include <string>

#include <gz/transport/TopicUtils.hh>

namespace rar_gz_watchdog
{

// "" if `topic` is not a valid gz topic as written (no repair), else its canonical form.
inline std::string CanonicalGzTopic(const std::string & topic)
{
  for (const unsigned char ch : topic) {
    if (ch <= 0x20 || ch == 0x7f) {     // whitespace and control characters (IsValidTopic accepts tab and newline)
      return "";
    }
  }
  std::string fq;
  if (!gz::transport::TopicUtils::IsValidTopic(topic) ||
    !gz::transport::TopicUtils::FullyQualifiedName("", "", topic, fq) || fq.rfind("@@", 0) != 0 || fq.size() < 3)
  {
    return "";
  }
  return fq.substr(2);
}

}  // namespace rar_gz_watchdog

#endif  // RAR_GZ_WATCHDOG__GZ_TOPIC_HPP_
