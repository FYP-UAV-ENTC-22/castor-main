// How the payload's pose reaches this drone.
//
//   /payload/vehicle/odom             nav_msgs/Odometry from the payload's ESP32 (zenoh-pico, UDP)
//   -> <ns>/localization/payload_link castor_interfaces/PayloadLink, once a second: rate, gaps, and the
//      delay (median, p99, max) of this second's poses
//
// The ESP32 reads this topic from every drone and sends it to the ground over LoRa, so the
// app shows each drone's link. Best effort, keep last 1: like any consumer of the payload's
// pose, only the newest one matters.

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "castor_interfaces/msg/payload_link.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

class PayloadLink : public rclcpp::Node {
public:
  PayloadLink() : Node("payload_link") {
    const auto ns = declare_parameter<std::string>("robot_namespace", "");
    robot_id_ = static_cast<uint32_t>(declare_parameter<int>("robot_id", 0));
    const auto topic = declare_parameter<std::string>("payload_odom_topic", "/payload/vehicle/odom");
    const std::string root = ns.empty() ? "" : "/" + ns;
    pub_ = create_publisher<castor_interfaces::msg::PayloadLink>(root + "/localization/payload_link", 10);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      topic, rclcpp::QoS(1).best_effort(), [this](const nav_msgs::msg::Odometry &m) { on_pose(m); });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { report(); });
  }

private:
  void on_pose(const nav_msgs::msg::Odometry &m) {
    const auto now = get_clock()->now();
    if (last_rx_.nanoseconds() > 0) max_gap_ms_ = std::max(max_gap_ms_, (now - last_rx_).seconds() * 1e3);
    last_rx_ = now;
    stamp_age_ms_ = (now - rclcpp::Time(m.header.stamp, now.get_clock_type())).seconds() * 1e3;
    delays_.push_back(stamp_age_ms_);
    ++window_;
    ++received_;
  }

  void report() {
    const auto now = get_clock()->now();
    castor_interfaces::msg::PayloadLink s;
    s.stamp = now;
    s.robot_id = robot_id_;
    s.rate_hz = static_cast<float>(window_);
    s.since_last_ms = last_rx_.nanoseconds() > 0 ? static_cast<float>((now - last_rx_).seconds() * 1e3) : -1.f;
    s.max_gap_ms = window_ >= 2 ? static_cast<float>(max_gap_ms_) : -1.f;
    s.stamp_age_ms = last_rx_.nanoseconds() > 0 ? static_cast<float>(stamp_age_ms_) : -1.f;
    s.received = received_;
    s.delay_p50_ms = s.delay_p99_ms = s.delay_max_ms = -1.f;
    if (!delays_.empty()) {
      std::sort(delays_.begin(), delays_.end());
      const auto at = [this](double q) { return static_cast<float>(delays_[static_cast<size_t>(q * (delays_.size() - 1) + 0.5)]); };
      s.delay_p50_ms = at(0.50);
      s.delay_p99_ms = at(0.99);
      s.delay_max_ms = static_cast<float>(delays_.back());
    }
    pub_->publish(s);
    delays_.clear();
    window_ = 0;
    max_gap_ms_ = 0;
  }

  uint32_t robot_id_{0};
  rclcpp::Time last_rx_{0, 0, RCL_ROS_TIME};
  double max_gap_ms_{0}, stamp_age_ms_{-1};
  std::vector<double> delays_;   // this second's pose delays [ms]
  uint32_t window_{0};
  uint64_t received_{0};
  rclcpp::Publisher<castor_interfaces::msg::PayloadLink>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PayloadLink>());
  rclcpp::shutdown();
  return 0;
}
