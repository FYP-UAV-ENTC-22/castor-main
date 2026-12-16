// TEMPORARY (feat/flight-tests): the app's team flight tests, one node per drone in the system layer.
//
//   /team/test                    castor_interfaces/TeamCommand from the app (LoRa -> the payload's ESP32):
//                                 "test <seq> start <1|2> <mode> <hold_s>", "test <seq> move <dir> <m>",
//                                 "test <seq> hold|land|abort"; robot_ids = the drones in the test
//   <ns>/vehicle/state, <ns>/vehicle/odom       PX4, through the vehicle component
//   <ns>/localization/map_to_odom, <ns>/localization/datum   the map frame (test 2), from world_frame
//   /<drone>/system/test          every teammate's state (and the leader's plan)
//   -> <ns>/vehicle/setpoint      50 Hz while it flies (PX4 Offboard or RAPTOR follows it)
//   -> <ns>/vehicle/command       offboard, raptor, arm, disarm, land, hold
//   -> <ns>/system/test           castor_interfaces/FlightTestState, 10 Hz (teammates, and the ESP for the app)
//
// The logic is castor_supervisor/flight_test.hpp. Nothing reaches PX4 unless robot.yaml has fc.control: true.
// Times are ROS time (the simulator's /clock with use_sim_time), the same clock on every drone.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <string>
#include <vector>

#include "castor_interfaces/msg/flight_test_state.hpp"
#include "castor_interfaces/msg/position_setpoint.hpp"
#include "castor_interfaces/msg/team_command.hpp"
#include "castor_interfaces/msg/vehicle_command.hpp"
#include "castor_interfaces/msg/vehicle_state.hpp"
#include "castor_supervisor/flight_test.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using castor_interfaces::msg::FlightTestState;
using castor_interfaces::msg::PositionSetpoint;
using castor_interfaces::msg::TeamCommand;
using castor_interfaces::msg::VehicleCommand;
using castor_interfaces::msg::VehicleState;
namespace ft = castor_supervisor::flight_test;

namespace {
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

ft::Report from_msg(const FlightTestState &m) {
  ft::Report r;
  r.stamp = rclcpp::Time(m.header.stamp).seconds();
  r.robot_id = m.robot_id;
  r.team_index = static_cast<int>(m.team_index);
  r.state = static_cast<ft::State>(m.state);
  r.reason = static_cast<ft::Reason>(m.reason);
  r.test = m.test;
  r.seq_done = m.seq_done;
  r.mode = m.mode;
  r.datum = m.datum_id;
  r.z_error_cm = m.z_error_cm;
  r.map_ok = m.map_ok;
  r.armed = m.armed;
  r.settled = m.settled;
  r.applied = m.applied;
  r.x = m.x;
  r.y = m.y;
  r.z = m.z;
  r.yaw = m.yaw;
  r.height = m.height;
  r.plan.seq = m.plan_seq;
  r.plan.phase = static_cast<ft::State>(m.plan_phase);
  r.plan.test = m.plan_test;
  r.plan.mode = m.plan_mode;
  r.plan.t0 = m.plan_t0;
  r.plan.duration = m.plan_duration;
  r.plan.level = m.plan_level;
  r.plan.psi = m.plan_psi;
  r.plan.ax = m.plan_ax;
  r.plan.ay = m.plan_ay;
  r.plan.hold_s = m.plan_hold_s;
  r.text = m.text;
  return r;
}

FlightTestState to_msg(const ft::Report &r) {
  FlightTestState m;
  m.robot_id = r.robot_id;
  m.team_index = static_cast<uint32_t>(r.team_index);
  m.state = r.state;
  m.reason = r.reason;
  m.test = r.test;
  m.seq_done = r.seq_done;
  m.mode = r.mode;
  m.datum_id = r.datum;
  m.z_error_cm = r.z_error_cm;
  m.map_ok = r.map_ok;
  m.armed = r.armed;
  m.settled = r.settled;
  m.applied = r.applied;
  m.x = r.x;
  m.y = r.y;
  m.z = r.z;
  m.yaw = r.yaw;
  m.height = r.height;
  m.plan_seq = r.plan.seq;
  m.plan_phase = r.plan.phase;
  m.plan_test = r.plan.test;
  m.plan_mode = r.plan.mode;
  m.plan_t0 = r.plan.t0;
  m.plan_duration = r.plan.duration;
  m.plan_level = r.plan.level;
  m.plan_psi = r.plan.psi;
  m.plan_ax = r.plan.ax;
  m.plan_ay = r.plan.ay;
  m.plan_hold_s = r.plan.hold_s;
  m.text = r.text;
  return m;
}
}  // namespace

class FlightTestNode : public rclcpp::Node {
public:
  FlightTestNode() : Node("flight_test"), sm_(ft::Config{}) {
    ft::Config cfg;
    cfg.robot_id = static_cast<uint32_t>(declare_parameter<int64_t>("robot_id", 0));
    ns_ = declare_parameter<std::string>("robot_namespace", "");
    cfg.team_index = static_cast<int>(declare_parameter<int64_t>("team_index", 0));
    cfg.control_enabled = declare_parameter<bool>("control_enabled", false);
    cfg.raptor_nav_state = static_cast<int>(declare_parameter<int64_t>("raptor_nav_state", cfg.raptor_nav_state));
    cfg.side = declare_parameter<double>("side", cfg.side);
    cfg.test1_height = declare_parameter<double>("test1_height", cfg.test1_height);
    cfg.test2_level = declare_parameter<double>("test2_level", cfg.test2_level);
    cfg.test2_extra = declare_parameter<double>("test2_extra", cfg.test2_extra);
    cfg.land_height = declare_parameter<double>("land_height", cfg.land_height);
    cfg.soft_landing = declare_parameter<bool>("soft_landing", cfg.soft_landing);
    cfg.v_touchdown = declare_parameter<double>("v_touchdown", cfg.v_touchdown);
    cfg.land_below = declare_parameter<double>("land_below", cfg.land_below);
    cfg.land_timeout_s = declare_parameter<double>("land_timeout_s", cfg.land_timeout_s);
    cfg.v_climb = declare_parameter<double>("v_climb", cfg.v_climb);
    cfg.v_descend = declare_parameter<double>("v_descend", cfg.v_descend);
    cfg.v_move = declare_parameter<double>("v_move", cfg.v_move);
    cfg.min_separation = declare_parameter<double>("min_separation", cfg.min_separation);
    cfg.geofence = declare_parameter<double>("geofence", cfg.geofence);
    vehicle_timeout_s_ = declare_parameter<double>("vehicle_timeout_s", 1.0);
    odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", 0.5);
    startup_guard_s_ = declare_parameter<double>("startup_guard_s", 5.0);
    sm_ = ft::FlightTest(cfg);
    robot_id_ = cfg.robot_id;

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
    const auto latched = rclcpp::QoS(1).transient_local();
    tf_sub_ = create_subscription<geometry_msgs::msg::TransformStamped>(
      root + "/localization/map_to_odom", latched, [this](const geometry_msgs::msg::TransformStamped &t) {
        offset_ = std::array<double, 3>{t.transform.translation.x, t.transform.translation.y,
                                        t.transform.translation.z};
      });
    datum_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>(
      root + "/localization/datum", latched, [this](const sensor_msgs::msg::NavSatFix &d) {
        const std::string &id = d.header.frame_id;
        datum_ = id == "launch" ? 0xFFFF : static_cast<uint16_t>(std::strtoul(id.c_str(), nullptr, 16));
      });
    cmd_sub_ = create_subscription<TeamCommand>("/team/test", 10, [this](const TeamCommand &c) { on_command(c); });

    setpoint_pub_ = create_publisher<PositionSetpoint>(root + "/vehicle/setpoint", 10);
    command_pub_ = create_publisher<VehicleCommand>(root + "/vehicle/command", 10);
    state_pub_ = create_publisher<FlightTestState>("test", 10);

    started_ = Clock::now();
    step_timer_ = create_wall_timer(20ms, [this] { step(); });
    state_timer_ = create_wall_timer(100ms, [this] { publish_state(); });
    discover_timer_ = create_wall_timer(1s, [this] { discover(); });
    RCLCPP_INFO(get_logger(), "robot %u, team slot %d; control %s%s", robot_id_, cfg.team_index,
                cfg.control_enabled ? "on" : "OFF (fc.control)",
                get_parameter("use_sim_time").as_bool() ? ", simulated time" : "");
  }

private:
  void on_command(const TeamCommand &c) {
    if (since(started_) < startup_guard_s_) {
      RCLCPP_WARN(get_logger(), "'%s' ignored: arrived within %.0f s of start-up", c.command.c_str(), startup_guard_s_);
      return;
    }
    auto cmd = ft::parse_command(c.command);
    if (!cmd) {
      RCLCPP_WARN(get_logger(), "bad /team/test '%s' ignored", c.command.c_str());
      return;
    }
    cmd->members.assign(c.robot_ids.begin(), c.robot_ids.end());
    if (!command_ || command_->seq != cmd->seq) RCLCPP_INFO(get_logger(), "app: %s", c.command.c_str());
    command_ = cmd;
  }

  void discover() {
    static const std::regex pattern("^/([a-z][a-z0-9_]*)/system/test$");
    for (const auto &[topic, types] : get_topic_names_and_types()) {
      std::smatch match;
      if (!std::regex_match(topic, match, pattern) || match[1] == ns_ || mate_subs_.count(topic)) continue;
      mate_subs_[topic] = create_subscription<FlightTestState>(topic, 10, [this](const FlightTestState &m) {
        if (m.robot_id == robot_id_) return;
        ft::Mate &mate = mates_[m.robot_id].first;
        mate.r = from_msg(m);
        mate.skew = now().seconds() - mate.r.stamp;
        mates_[m.robot_id].second = Clock::now();
      });
      RCLCPP_INFO(get_logger(), "watching teammate %s", topic.c_str());
    }
  }

  void step() {
    ft::Inputs in;
    in.t = now().seconds();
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
    in.offset = offset_;
    in.datum = offset_ ? datum_ : 0;
    in.command = command_;
    command_.reset();
    for (auto &[id, m] : mates_) {
      ft::Mate mate = m.first;
      mate.age = since(m.second);
      in.mates.push_back(mate);
    }

    const ft::Outputs out = sm_.step(in);
    last_ = out.report;
    if (out.report.state != logged_state_ || out.report.reason != logged_reason_ || out.report.applied != logged_plan_) {
      RCLCPP_INFO(get_logger(), "%s (plan %u)", out.report.text.c_str(), out.report.applied);
      logged_state_ = out.report.state;
      logged_reason_ = out.report.reason;
      logged_plan_ = out.report.applied;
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
    if (out.fc != ft::Fc::NONE) {
      VehicleCommand c;
      c.stamp = now();
      switch (out.fc) {
        case ft::Fc::OFFBOARD: c.command = VehicleCommand::OFFBOARD; break;
        case ft::Fc::RAPTOR: c.command = VehicleCommand::RAPTOR; break;
        case ft::Fc::ARM: c.command = VehicleCommand::ARM; break;
        case ft::Fc::DISARM: c.command = VehicleCommand::DISARM; break;
        case ft::Fc::LAND: c.command = VehicleCommand::LAND; break;
        case ft::Fc::HOLD: c.command = VehicleCommand::HOLD; break;
        case ft::Fc::NONE: break;
      }
      command_pub_->publish(c);
      RCLCPP_INFO(get_logger(), "-> vehicle: %s", c.command.c_str());
    }
  }

  void publish_state() {
    if (!last_) return;
    FlightTestState m = to_msg(*last_);
    m.header.stamp = now();
    m.header.frame_id = "map";
    state_pub_->publish(m);
  }

  std::string ns_;
  uint32_t robot_id_{0};
  double vehicle_timeout_s_{1.0}, odom_timeout_s_{0.5}, startup_guard_s_{5.0};
  ft::FlightTest sm_;
  std::optional<ft::Report> last_;
  uint8_t logged_state_{255}, logged_reason_{255};
  uint16_t logged_plan_{0};

  std::optional<VehicleState> vehicle_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  Clock::time_point vehicle_at_, odom_at_, started_;
  std::optional<std::array<double, 3>> offset_;
  uint16_t datum_{0};
  std::optional<ft::Command> command_;
  std::map<uint32_t, std::pair<ft::Mate, Clock::time_point>> mates_;

  rclcpp::Subscription<VehicleState>::SharedPtr vehicle_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr tf_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr datum_sub_;
  rclcpp::Subscription<TeamCommand>::SharedPtr cmd_sub_;
  std::map<std::string, rclcpp::Subscription<FlightTestState>::SharedPtr> mate_subs_;
  rclcpp::Publisher<PositionSetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<FlightTestState>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr step_timer_, state_timer_, discover_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FlightTestNode>());
  rclcpp::shutdown();
  return 0;
}
