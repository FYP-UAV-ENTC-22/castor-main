// CASTOR RAPTOR figure-8 node: one per drone, in the system layer. The app's RAPTOR switch.
//
//   /team/raptor                  castor_interfaces/TeamCommand, command "figure8", robot_ids = the drones whose
//                                 switch is on (empty = none). The app sends it over LoRa to the payload's ESP32,
//                                 which repeats it to every drone twice a second. It is a level, not an event.
//   <ns>/vehicle/state, <ns>/vehicle/odom   what PX4 reports, through the vehicle component
//   -> <ns>/vehicle/setpoint      the 8, 50 Hz, only while engaging, flying, returning or leaving
//   -> <ns>/vehicle/command       raptor (to start), position / hold (to end)
//   -> <ns>/system/raptor         castor_interfaces/RaptorState, 5 Hz (the ESP sends it to the app)
//
// The state machine is castor_supervisor/raptor8.hpp. Nothing reaches PX4 unless robot.yaml has
// fc.control: true (then the vehicle component forwards setpoints and commands); without it a switch-on
// is refused with that reason.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include "castor_interfaces/msg/position_setpoint.hpp"
#include "castor_interfaces/msg/raptor_state.hpp"
#include "castor_interfaces/msg/team_command.hpp"
#include "castor_interfaces/msg/vehicle_command.hpp"
#include "castor_interfaces/msg/vehicle_state.hpp"
#include "castor_supervisor/raptor8.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using castor_interfaces::msg::PositionSetpoint;
using castor_interfaces::msg::RaptorState;
using castor_interfaces::msg::TeamCommand;
using castor_interfaces::msg::VehicleCommand;
using castor_interfaces::msg::VehicleState;
namespace r = castor_supervisor::raptor8;

namespace {
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }
}  // namespace

class Raptor8Node : public rclcpp::Node {
public:
  Raptor8Node() : Node("raptor8"), sm_(r::Config{}) {
    robot_id_ = static_cast<uint32_t>(declare_parameter<int64_t>("robot_id", 0));
    ns_ = declare_parameter<std::string>("robot_namespace", "");
    r::Config cfg;
    cfg.control_enabled = declare_parameter<bool>("control_enabled", false);
    cfg.length = declare_parameter<double>("length", cfg.length);
    cfg.width = declare_parameter<double>("width", cfg.width);
    cfg.period_s = declare_parameter<double>("period_s", cfg.period_s);
    cfg.ramp_s = declare_parameter<double>("ramp_s", cfg.ramp_s);
    cfg.min_height = declare_parameter<double>("min_height", cfg.min_height);
    cfg.engage_timeout_s = declare_parameter<double>("engage_timeout_s", cfg.engage_timeout_s);
    cfg.command_timeout_s = declare_parameter<double>("command_timeout_s", cfg.command_timeout_s);
    cfg.leave_timeout_s = declare_parameter<double>("leave_timeout_s", cfg.leave_timeout_s);
    cfg.raptor_nav_state = static_cast<int>(declare_parameter<int64_t>("raptor_nav_state", cfg.raptor_nav_state));
    vehicle_timeout_s_ = declare_parameter<double>("vehicle_timeout_s", 1.0);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    command_timeout_s_ = cfg.command_timeout_s;
    sm_ = r::Raptor8(cfg);

    const std::string root = ns_.empty() ? "" : "/" + ns_;
    vehicle_sub_ = create_subscription<VehicleState>(root + "/vehicle/state", 10, [this](const VehicleState &s) {
      vehicle_ = s;
      vehicle_at_ = Clock::now();
    });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(root + "/vehicle/odom", 10,
                                                             [this](const nav_msgs::msg::Odometry &o) {
                                                               odom_ = o;
                                                               odom_at_ = Clock::now();
                                                             });
    switch_sub_ = create_subscription<TeamCommand>("/team/raptor", 10, [this](const TeamCommand &c) {
      if (c.command != "figure8") return;
      switch_on_ = std::find(c.robot_ids.begin(), c.robot_ids.end(), robot_id_) != c.robot_ids.end();
      switch_new_ = true;
      switch_at_ = Clock::now();
    });

    setpoint_pub_ = create_publisher<PositionSetpoint>(root + "/vehicle/setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>(root + "/vehicle/command", 10);
    state_pub_ = create_publisher<RaptorState>("raptor", 10);

    t0_ = Clock::now();
    step_timer_ = create_wall_timer(20ms, [this] { step(); });
    state_timer_ = create_wall_timer(200ms, [this] { publish_state(); });
    RCLCPP_INFO(get_logger(), "robot %u: 8 of %.1f x %.1f m, %.1f s a lap, from %.1f m up; control %s", robot_id_,
                cfg.length, cfg.width, cfg.period_s, cfg.min_height, cfg.control_enabled ? "on" : "OFF (fc.control)");
  }

private:
  void step() {
    r::Inputs in;
    in.t = since(t0_);
    if (vehicle_ && since(vehicle_at_) < vehicle_timeout_s_ && vehicle_->fc_connected) {
      in.vehicle_fresh = true;
      in.armed = vehicle_->armed;
      in.landed = vehicle_->landed;
      in.failsafe = vehicle_->failsafe;
      in.nav_state = vehicle_->nav_state;
    }
    if (odom_ && since(odom_at_) < odom_timeout_s_) {
      in.odom_fresh = true;
      const auto &p = odom_->pose.pose.position;
      const auto &q = odom_->pose.pose.orientation;
      in.x = p.x;
      in.y = p.y;
      in.z = p.z;
      in.yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    }
    if (switch_new_) in.switch_on = switch_on_;
    switch_new_ = false;
    in.command_fresh = switch_at_ && since(*switch_at_) < command_timeout_s_;

    const r::Outputs out = sm_.step(in);
    last_ = out;
    if (out.state != logged_state_ || out.reason != logged_reason_) {
      RCLCPP_INFO(get_logger(), "%s", out.text.c_str());
      logged_state_ = out.state;
      logged_reason_ = out.reason;
      publish_state();
    }
    if (out.setpoint) {
      PositionSetpoint sp;
      sp.header.stamp = now();
      sp.header.frame_id = odom_ ? odom_->header.frame_id : "";
      sp.position.x = out.setpoint->x;
      sp.position.y = out.setpoint->y;
      sp.position.z = out.setpoint->z;
      sp.velocity.x = out.setpoint->vx;
      sp.velocity.y = out.setpoint->vy;
      sp.velocity.z = out.setpoint->vz;
      sp.yaw = out.setpoint->yaw;
      sp.yaw_rate = out.setpoint->yaw_rate;
      setpoint_pub_->publish(sp);
    }
    if (out.command != r::Command::NONE) {
      VehicleCommand c;
      c.stamp = now();
      c.command = out.command == r::Command::RAPTOR     ? VehicleCommand::RAPTOR
                  : out.command == r::Command::POSITION ? VehicleCommand::POSITION
                                                        : VehicleCommand::HOLD;
      command_pub_->publish(c);
      RCLCPP_INFO(get_logger(), "-> vehicle: %s", c.command.c_str());
    }
  }

  void publish_state() {
    RaptorState s;
    s.header.stamp = now();
    s.robot_id = robot_id_;
    s.state = last_.state;
    s.reason = last_.reason;
    s.laps = last_.laps;
    s.text = last_.text.empty() ? "off" : last_.text;
    state_pub_->publish(s);
  }

  uint32_t robot_id_{0};
  std::string ns_;
  double vehicle_timeout_s_{1.0}, odom_timeout_s_{0.5}, command_timeout_s_{5.0};
  r::Raptor8 sm_;
  r::Outputs last_;
  uint8_t logged_state_{r::OFF}, logged_reason_{r::NONE};

  std::optional<VehicleState> vehicle_;
  Clock::time_point vehicle_at_, odom_at_, t0_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  bool switch_on_{false}, switch_new_{false};
  std::optional<Clock::time_point> switch_at_;

  rclcpp::Subscription<VehicleState>::SharedPtr vehicle_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<TeamCommand>::SharedPtr switch_sub_;
  rclcpp::Publisher<PositionSetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<RaptorState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr step_timer_, state_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Raptor8Node>());
  rclcpp::shutdown();
  return 0;
}
