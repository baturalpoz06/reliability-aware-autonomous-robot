// CmdVelWatchdog: gz-sim system that sits between the ROS bridge and the DiffDrive system, in the Gazebo server
// process, and zeroes the drive command when no fresh command arrived for <timeout> seconds of simulation time.
//
//   ros_gz_bridge -> gz <input_topic> -> CmdVelWatchdog -> gz <output_topic> -> DiffDrive (<topic> = output_topic)
//
// SDF parameters (inside the <plugin> element; validated by watchdog_config.hpp, Task 6.7):
//   <input_topic>         gz topic carrying the commands (optional, default /cmd_vel)
//   <output_topic>        gz topic the DiffDrive system subscribes to (required)
//   <status_topic>        gz.msgs.StringMsg diagnostics (optional, default /cmd_vel_watchdog/status)
//   <timeout>             seconds of simulation time without a valid command before zero is applied (required,
//                         0.01 <= timeout <= 0.5)
//   <zero_repeat_period>  seconds between repeated zeros while stale (optional, default 0.1, 0.01 <= value <= timeout)
//   <status_period>       seconds between periodic status messages (optional, default 0.5, 0.01 <= value <= 10)
// Numbers must parse completely; unknown or repeated elements are rejected; topics must be valid as written (no
// repair) and pairwise different as gz-transport resolves them ("cmd_vel" = "/cmd_vel" = "/cmd_vel/").
//
// Every message on the output topic carries the simulation time of the step that issued it (header.stamp) and a
// header data entry "rar_watchdog" = input | initial | timeout | repeat | clock_reset | invalid_input.
// On an invalid configuration, or any exception while configuring, nothing is advertised or subscribed and PreUpdate
// does nothing, and the status topic stays silent. This fails closed only as far as the model routes DiffDrive's
// input exclusively through <output_topic> and nothing else publishes there (simulation; checked by the model tests
// and experiment check O2, not by this plugin).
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
#include "rar_gz_watchdog/gz_topic.hpp"
#include "rar_gz_watchdog/watchdog_config.hpp"

namespace rar_gz_watchdog
{

namespace
{
bool Finite(const gz::msgs::Twist & m)
{
  return std::isfinite(m.linear().x()) && std::isfinite(m.linear().y()) && std::isfinite(m.linear().z()) &&
         std::isfinite(m.angular().x()) && std::isfinite(m.angular().y()) && std::isfinite(m.angular().z());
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
    try {
      this->ConfigureOrFailClosed(sdf);
    } catch (const std::exception & ex) {
      this->FailClosed(std::string("exception while configuring: ") + ex.what());
    } catch (...) {
      this->FailClosed("unknown exception while configuring");
    }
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
  void ConfigureOrFailClosed(const std::shared_ptr<const sdf::Element> & sdf)
  {
    // Raw child texts, every occurrence, no defaults and no sdformat type conversion (its parse result was ignored).
    RawElements raw;
    for (sdf::ElementPtr e = sdf ? sdf->GetFirstElement() : nullptr; e; e = e->GetNextElement()) {
      raw[e->GetName()].push_back(e->GetValue() ? e->GetValue()->GetAsString() : std::string());
    }
    const ConfigResult r = ValidateConfig(raw, CanonicalGzTopic);
    if (!r.ok) {
      std::string all;
      for (const std::string & err : r.errors) {
        all += (all.empty() ? "" : "; ") + err;
      }
      this->FailClosed(all);
      return;
    }
    const WatchdogConfig & c = r.config;
    this->logic_ = std::make_unique<CommandWatchdog>(c.timeout_ns, c.zero_repeat_ns);
    this->status_period_ns_ = c.status_period_ns;
    this->out_pub_ = this->node_.Advertise<gz::msgs::Twist>(c.output_topic);
    this->status_pub_ = this->node_.Advertise<gz::msgs::StringMsg>(c.status_topic);
    if (!this->out_pub_ || !this->status_pub_ || !this->node_.Subscribe(c.input_topic, &CmdVelWatchdog::OnCmd, this)) {
      this->FailClosed("could not advertise " + c.output_topic + " / " + c.status_topic + " or subscribe " +
        c.input_topic);
      return;
    }
    gzmsg << "[CmdVelWatchdog] " << c.input_topic << " -> " << c.output_topic << ", timeout " << c.timeout_s
          << " s (sim), zero repeat " << c.zero_repeat_s << " s, status on " << c.status_topic << std::endl;
  }

  // Leaves the system inert: no logic (PreUpdate returns at once), nothing advertised, nothing subscribed. Called from
  // Configure's exception handlers too, so nothing here may throw out of it.
  void FailClosed(const std::string & why) noexcept
  {
    this->logic_.reset();               // first: PreUpdate is inert even if the cleanup below fails
    try {
      for (const std::string & t : this->node_.SubscribedTopics()) {
        this->node_.Unsubscribe(t);
      }
      this->out_pub_ = gz::transport::Node::Publisher();
      this->status_pub_ = gz::transport::Node::Publisher();
      gzerr << "[CmdVelWatchdog] invalid configuration: " << why
            << "; not forwarding any command: the drive receives none from this plugin" << std::endl;
    } catch (...) {
    }
  }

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
  // Declared after mutex_ and latest_, so it is destroyed (and unsubscribes OnCmd, which uses them) before them. The
  // publishers below are destroyed before it.
  gz::transport::Node node_;
  gz::transport::Node::Publisher out_pub_;
  gz::transport::Node::Publisher status_pub_;
};

}  // namespace rar_gz_watchdog

GZ_ADD_PLUGIN(
  rar_gz_watchdog::CmdVelWatchdog, gz::sim::System,
  rar_gz_watchdog::CmdVelWatchdog::ISystemConfigure,
  rar_gz_watchdog::CmdVelWatchdog::ISystemPreUpdate)
