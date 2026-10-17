// CmdVelWatchdog: gz-sim system that sits between the ROS bridge and the DiffDrive system, in the Gazebo server
// process, and zeroes the drive command when no fresh command arrived for <timeout> seconds of simulation time.
//
//   ros_gz_bridge -> gz <input_topic> -> CmdVelWatchdog -> gz <output_topic> -> DiffDrive (<topic> = output_topic)
//
// SDF parameters (inside the <plugin> element):
//   <input_topic>         gz topic carrying the commands (default /cmd_vel)
//   <output_topic>        gz topic the DiffDrive system subscribes to (required, must differ from the input)
//   <status_topic>        gz.msgs.StringMsg diagnostics (default /cmd_vel_watchdog/status)
//   <timeout>             seconds of simulation time without a valid command before zero is applied (default 0.25)
//   <zero_repeat_period>  seconds between repeated zeros while stale (default 0.1)
//   <status_period>       seconds between periodic status messages (default 0.5)
//
// Every message on the output topic carries the simulation time of the step that issued it (header.stamp) and a
// header data entry "rar_watchdog" = input | initial | timeout | repeat | clock_reset | invalid_input.
// On an invalid configuration nothing is advertised: DiffDrive then receives no command at all (fails closed).
#include <cmath>
#include <cstdint>
#include <mutex>
#include <sstream>
#include <string>

#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/twist.pb.h>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>

#include "rar_gz_watchdog/command_watchdog.hpp"

namespace rar_gz_watchdog
{

namespace
{
bool Finite(const gz::msgs::Twist & m)
{
  return std::isfinite(m.linear().x()) && std::isfinite(m.linear().y()) && std::isfinite(m.linear().z()) &&
         std::isfinite(m.angular().x()) && std::isfinite(m.angular().y()) && std::isfinite(m.angular().z());
}

int64_t ToNs(double seconds)
{
  return static_cast<int64_t>(std::llround(seconds * 1e9));
}

double ToS(int64_t ns)
{
  return static_cast<double>(ns) * 1e-9;
}

void Stamp(gz::msgs::Header * h, int64_t ns, const char * reason, int64_t last_input_ns, bool has_input)
{
  h->mutable_stamp()->set_sec(ns / 1000000000);
  h->mutable_stamp()->set_nsec(static_cast<int32_t>(ns % 1000000000));
  h->clear_data();
  auto * d = h->add_data();
  d->set_key("rar_watchdog");
  d->add_value(reason);
  auto * t = h->add_data();
  t->set_key("t_last_input");
  t->add_value(has_input ? std::to_string(ToS(last_input_ns)) : std::string("none"));
}
}  // namespace

class CmdVelWatchdog : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    const std::string input = sdf->Get<std::string>("input_topic", "/cmd_vel").first;
    const std::string output = sdf->HasElement("output_topic") ? sdf->Get<std::string>("output_topic") : "";
    const std::string status = sdf->Get<std::string>("status_topic", "/cmd_vel_watchdog/status").first;
    const double timeout = sdf->Get<double>("timeout", 0.25).first;
    const double repeat = sdf->Get<double>("zero_repeat_period", 0.1).first;
    const double status_period = sdf->Get<double>("status_period", 0.5).first;

    const std::string in = gz::transport::TopicUtils::AsValidTopic(input);
    const std::string out = gz::transport::TopicUtils::AsValidTopic(output);
    const std::string st = gz::transport::TopicUtils::AsValidTopic(status);
    if (in.empty() || out.empty() || st.empty() || in == out || out == st || in == st ||
      !(std::isfinite(timeout) && timeout > 0.0) || !(std::isfinite(repeat) && repeat > 0.0) ||
      !(std::isfinite(status_period) && status_period > 0.0))
    {
      gzerr << "[CmdVelWatchdog] invalid configuration (input [" << input << "], output [" << output
            << "], status [" << status << "], timeout " << timeout << ", zero_repeat_period " << repeat
            << ", status_period " << status_period << "); not forwarding any command: the drive receives none"
            << std::endl;
      return;
    }
    this->logic_ = std::make_unique<CommandWatchdog>(ToNs(timeout), ToNs(repeat));
    this->status_period_ns_ = ToNs(status_period);
    this->out_pub_ = this->node_.Advertise<gz::msgs::Twist>(out);
    this->status_pub_ = this->node_.Advertise<gz::msgs::StringMsg>(st);
    if (!this->out_pub_ || !this->status_pub_ ||
      !this->node_.Subscribe(in, &CmdVelWatchdog::OnCmd, this))
    {
      gzerr << "[CmdVelWatchdog] could not advertise/subscribe; not forwarding any command" << std::endl;
      this->logic_.reset();
      return;
    }
    gzmsg << "[CmdVelWatchdog] " << in << " -> " << out << ", timeout " << timeout << " s (sim), zero repeat "
          << repeat << " s, status on " << st << std::endl;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override
  {
    if (!this->logic_) {
      return;
    }
    gz::msgs::Twist cmd;
    bool has_input = false;
    {
      std::lock_guard<std::mutex> lock(this->mutex_);
      if (this->pending_) {
        cmd = this->latest_;
        this->pending_ = false;
        has_input = true;
      }
    }
    const int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
    const State before = this->logic_->state();
    const Decision d = this->logic_->Step(now, has_input, has_input && Finite(cmd));
    if (d.action == Action::kForward) {
      Stamp(cmd.mutable_header(), now, ToString(d.reason), this->logic_->last_input_ns(), true);
      this->out_pub_.Publish(cmd);
    } else if (d.action == Action::kZero) {
      gz::msgs::Twist zero;
      zero.mutable_linear();
      zero.mutable_angular();
      Stamp(zero.mutable_header(), now, ToString(d.reason), this->logic_->last_input_ns(),
        this->logic_->has_input());
      this->out_pub_.Publish(zero);
      if (d.reason == Reason::kTimeout || d.reason == Reason::kClockReset || d.reason == Reason::kInvalidInput) {
        gzwarn << "[CmdVelWatchdog] zero velocity applied (" << ToString(d.reason) << ") at sim t="
               << ToS(now) << std::endl;
      }
    }
    if (this->logic_->state() != before || d.reason == Reason::kTimeout || d.reason == Reason::kInitial ||
      now - this->last_status_ns_ >= this->status_period_ns_ || now < this->last_status_ns_)
    {
      this->PublishStatus(now);
    }
  }

private:
  void OnCmd(const gz::msgs::Twist & msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex_);
    this->latest_ = msg;
    this->pending_ = true;
  }

  void PublishStatus(int64_t now)
  {
    const CommandWatchdog & w = *this->logic_;
    std::ostringstream s;
    s << "state=" << ToString(w.state()) << " t=" << ToS(now)
      << " t_last_input=" << (w.has_input() ? std::to_string(ToS(w.last_input_ns())) : std::string("none"))
      << " timeout=" << ToS(w.timeout_ns()) << " inputs=" << w.inputs() << " timeouts=" << w.timeouts()
      << " invalid=" << w.invalid_inputs() << " clock_resets=" << w.clock_resets();
    gz::msgs::StringMsg m;
    m.mutable_header()->mutable_stamp()->set_sec(now / 1000000000);
    m.mutable_header()->mutable_stamp()->set_nsec(static_cast<int32_t>(now % 1000000000));
    m.set_data(s.str());
    this->status_pub_.Publish(m);
    this->last_status_ns_ = now;
  }

  std::unique_ptr<CommandWatchdog> logic_;
  int64_t status_period_ns_{0};
  int64_t last_status_ns_{0};
  std::mutex mutex_;
  gz::msgs::Twist latest_;
  bool pending_{false};
  // Declared last so it is destroyed first: its subscription callback (OnCmd) uses mutex_ and latest_.
  gz::transport::Node node_;
  gz::transport::Node::Publisher out_pub_;
  gz::transport::Node::Publisher status_pub_;
};

}  // namespace rar_gz_watchdog

GZ_ADD_PLUGIN(
  rar_gz_watchdog::CmdVelWatchdog, gz::sim::System,
  rar_gz_watchdog::CmdVelWatchdog::ISystemConfigure,
  rar_gz_watchdog::CmdVelWatchdog::ISystemPreUpdate)
