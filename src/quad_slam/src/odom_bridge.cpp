// Converts GLIM's IMU-frame odometry (/glim_ros/odom: child = livox_imu, twist = IMU velocity in odom frame)
// into a REP-105 style /odom (child = base_link, twist in base_link), and publishes 1 Hz /diagnostics.
// GLIM itself publishes the map->odom->base_link TF; this node publishes no TF.
#include <chrono>
#include <deque>
#include <optional>

#include <Eigen/Geometry>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class OdomBridge : public rclcpp::Node {
public:
  OdomBridge() : Node("odom_bridge"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    stale_sec_ = declare_parameter<double>("stale_sec", 0.5);
    pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "glim_odom", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { on_odom(*msg); });
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_diagnostics(); });
  }

private:
  void on_odom(const nav_msgs::msg::Odometry& in) {
    if (!T_imu_base_) {
      try {  // static mount, looked up once
        T_imu_base_ = tf2::transformToEigen(tf_buffer_.lookupTransform(in.child_frame_id, base_frame_, tf2::TimePointZero));
      } catch (const tf2::TransformException& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "waiting for TF %s -> %s: %s", in.child_frame_id.c_str(), base_frame_.c_str(), e.what());
        return;
      }
    }
    Eigen::Isometry3d T_odom_imu;
    tf2::fromMsg(in.pose.pose, T_odom_imu);
    const Eigen::Isometry3d T_odom_base = T_odom_imu * *T_imu_base_;
    const double t = rclcpp::Time(in.header.stamp).seconds();

    // GLIM gives no angular rate: difference consecutive IMU orientations (body frame).
    Eigen::Vector3d w_imu = Eigen::Vector3d::Zero();
    if (prev_ && t > prev_->first) {
      const Eigen::AngleAxisd d(prev_->second.linear().transpose() * T_odom_imu.linear());
      w_imu = d.axis() * d.angle() / (t - prev_->first);
    }
    prev_ = std::make_pair(t, T_odom_imu);

    const Eigen::Vector3d v_imu_odom(in.twist.twist.linear.x, in.twist.twist.linear.y, in.twist.twist.linear.z);
    const Eigen::Vector3d w_odom = T_odom_imu.linear() * w_imu;
    const Eigen::Vector3d r_odom = T_odom_imu.linear() * T_imu_base_->translation();  // imu -> base lever arm
    const Eigen::Vector3d v_base = T_odom_base.linear().transpose() * (v_imu_odom + w_odom.cross(r_odom));
    const Eigen::Vector3d w_base = T_imu_base_->linear().transpose() * w_imu;

    nav_msgs::msg::Odometry out;
    out.header = in.header;
    out.child_frame_id = base_frame_;
    out.pose.pose = tf2::toMsg(T_odom_base);
    out.twist.twist.linear = tf2::toMsg2(v_base);
    tf2::toMsg(w_base, out.twist.twist.angular);
    pub_->publish(out);

    const auto now = this->now();
    latency_ = (now - rclcpp::Time(in.header.stamp)).seconds();
    stamps_.push_back(now);
    while (!stamps_.empty() && (now - stamps_.front()).seconds() > 5.0) stamps_.pop_front();
  }

  void publish_diagnostics() {
    const auto now = this->now();
    while (!stamps_.empty() && (now - stamps_.front()).seconds() > 5.0) stamps_.pop_front();
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "quad_slam: GLIM odometry";
    s.hardware_id = "livox_mid360s";
    const double age = stamps_.empty() ? -1.0 : (now - stamps_.back()).seconds();
    if (!T_imu_base_) {
      s.level = s.WARN; s.message = "waiting for odometry / TF";
    } else if (age < 0.0 || age > stale_sec_) {
      s.level = s.ERROR; s.message = "odometry stale";
    } else {
      s.level = s.OK; s.message = "ok";
    }
    auto kv = [&](const char* k, double v) {
      diagnostic_msgs::msg::KeyValue x; x.key = k; x.value = std::to_string(v); s.values.push_back(x);
    };
    kv("odom_rate_hz", stamps_.size() / 5.0);
    kv("last_odom_age_s", age);
    kv("stamp_to_publish_latency_s", latency_);
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = now;
    a.status.push_back(s);
    diag_pub_->publish(a);
  }

  std::string base_frame_;
  double stale_sec_, latency_ = 0.0;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::optional<Eigen::Isometry3d> T_imu_base_;
  std::optional<std::pair<double, Eigen::Isometry3d>> prev_;
  std::deque<rclcpp::Time> stamps_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomBridge>());
  rclcpp::shutdown();
  return 0;
}
