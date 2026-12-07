#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "go2edu_sensor_adapter/lidar_processing.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace go2edu_sensor_adapter {

class LidarProcessorNode : public rclcpp::Node {
 public:
  LidarProcessorNode() : Node("lidar_processor_node") {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/go2edu/lidar/points");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    health_topic_ = declare_parameter<std::string>("health_topic", "/go2edu/health/sensors");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_footprint");

    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.08);
    health_rate_hz_ = declare_parameter<double>("health_rate_hz", 10.0);
    sensor_fresh_timeout_sec_ = declare_parameter<double>("sensor_fresh_timeout_sec", 0.50);
    scan_time_sec_ = declare_parameter<double>("scan_time_sec", 0.10);

    cfg_.body_box_half_x = declare_parameter<double>("body_box_half_x", 0.42);
    cfg_.body_box_half_y = declare_parameter<double>("body_box_half_y", 0.26);
    cfg_.z_min = declare_parameter<double>("z_min", 0.12);
    cfg_.z_max = declare_parameter<double>("z_max", 0.90);
    cfg_.num_rays = declare_parameter<int>("num_rays", 360);
    cfg_.range_min = declare_parameter<double>("range_min", 0.15);
    cfg_.range_max = declare_parameter<double>("range_max", 15.0);
    cfg_.outlier_filter_enabled = declare_parameter<bool>("outlier_filter_enabled", true);
    cfg_.outlier_radius_m = declare_parameter<double>("outlier_radius_m", 0.18);
    cfg_.outlier_min_neighbors = declare_parameter<int>("outlier_min_neighbors", 1);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::QoS(10).reliable());
    health_pub_ = create_publisher<std_msgs::msg::String>(
        health_topic_, rclcpp::QoS(10).reliable());

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LidarProcessorNode::cloudCallback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        std::bind(&LidarProcessorNode::imuCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(10),
        std::bind(&LidarProcessorNode::odomCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, health_rate_hz_));
    health_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&LidarProcessorNode::publishHealth, this));

    RCLCPP_INFO(
        get_logger(),
        "lidar_processor_node started: %s -> %s (frame=%s, rays=%d, box=(%.2f,%.2f), z=[%.2f,%.2f])",
        cloud_topic_.c_str(), scan_topic_.c_str(), target_frame_.c_str(),
        cfg_.num_rays, cfg_.body_box_half_x, cfg_.body_box_half_y,
        cfg_.z_min, cfg_.z_max);
  }

 private:
  void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr) {
    last_imu_steady_ = std::chrono::steady_clock::now();
    has_imu_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr) {
    last_odom_steady_ = std::chrono::steady_clock::now();
    has_odom_ = true;
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    if (has_lidar_) {
      const double dt = std::chrono::duration<double>(now_steady - last_lidar_steady_).count();
      if (dt > 1e-4) {
        const double inst_hz = 1.0 / dt;
        lidar_hz_ = (lidar_hz_ <= 0.0) ? inst_hz : (0.8 * lidar_hz_ + 0.2 * inst_hz);
      }
    }
    last_lidar_steady_ = now_steady;
    has_lidar_ = true;

    sensor_msgs::msg::PointCloud2 cloud_tf;
    if (msg->header.frame_id == target_frame_) {
      cloud_tf = *msg;
      tf_ok_ = true;
    } else {
      try {
        geometry_msgs::msg::TransformStamped tf_stamped;
        if (tf_buffer_->canTransform(
                target_frame_, msg->header.frame_id, msg->header.stamp,
                tf2::durationFromSec(tf_timeout_sec_))) {
          tf_stamped = tf_buffer_->lookupTransform(
              target_frame_, msg->header.frame_id, msg->header.stamp);
        } else {
          tf_stamped = tf_buffer_->lookupTransform(
              target_frame_, msg->header.frame_id, tf2::TimePointZero);
        }
        tf2::doTransform(*msg, cloud_tf, tf_stamped);
        tf_ok_ = true;
      } catch (const tf2::TransformException& ex) {
        tf_ok_ = false;
        ++tf_fail_count_;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "TF transform %s -> %s failed: %s",
            msg->header.frame_id.c_str(), target_frame_.c_str(), ex.what());
        return;
      }
    }

    std::vector<Point3f> points;
    points.reserve(static_cast<size_t>(cloud_tf.width) * cloud_tf.height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud_tf, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud_tf, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud_tf, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        points.push_back(Point3f{*iter_x, *iter_y, *iter_z});
      }
    } catch (const std::exception& ex) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "PointCloud2 xyz read failed: %s", ex.what());
      return;
    }

    const ScanProjectionResult proj = processPointsToScan(points, cfg_);
    last_proj_ = proj;

    constexpr double kPi = 3.14159265358979323846;
    const double angle_inc = (2.0 * kPi) / static_cast<double>(std::max(1, cfg_.num_rays));

    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = msg->header.stamp;
    scan.header.frame_id = target_frame_;
    scan.angle_min = static_cast<float>(-kPi);
    scan.angle_increment = static_cast<float>(angle_inc);
    scan.angle_max = static_cast<float>(-kPi + (cfg_.num_rays - 1) * angle_inc);
    scan.time_increment = 0.0f;
    scan.scan_time = static_cast<float>(scan_time_sec_);
    scan.range_min = static_cast<float>(cfg_.range_min);
    scan.range_max = static_cast<float>(cfg_.range_max);
    scan.ranges = proj.ranges;

    scan_pub_->publish(scan);
  }

  void publishHealth() {
    const auto now_steady = std::chrono::steady_clock::now();
    const double lidar_age = has_lidar_
        ? std::chrono::duration<double>(now_steady - last_lidar_steady_).count()
        : 999.0;
    const double imu_age = has_imu_
        ? std::chrono::duration<double>(now_steady - last_imu_steady_).count()
        : 999.0;
    const double odom_age = has_odom_
        ? std::chrono::duration<double>(now_steady - last_odom_steady_).count()
        : 999.0;

    const bool lidar_healthy =
        has_lidar_ && (lidar_age <= sensor_fresh_timeout_sec_) && tf_ok_;
    const bool imu_healthy =
        has_imu_ && (imu_age <= sensor_fresh_timeout_sec_);
    const bool odom_healthy =
        has_odom_ && (odom_age <= sensor_fresh_timeout_sec_);

    std::ostringstream os;
    os << std::fixed << std::setprecision(4)
       << "{"
       << "\"stamp_sec\":" << this->now().seconds() << ","
       << "\"lidar_healthy\":" << (lidar_healthy ? "true" : "false") << ","
       << "\"lidar_age_sec\":" << lidar_age << ","
       << "\"lidar_hz\":" << lidar_hz_ << ","
       << "\"tf_ok\":" << (tf_ok_ ? "true" : "false") << ","
       << "\"tf_fail_count\":" << tf_fail_count_ << ","
       << "\"raw_points\":" << last_proj_.raw_count << ","
       << "\"filtered_points\":" << last_proj_.filtered_points.size() << ","
       << "\"outlier_rejected\":" << last_proj_.outlier_rejected_count << ","
       << "\"valid_scan_rays\":" << last_proj_.valid_rays << ","
       << "\"imu_healthy\":" << (imu_healthy ? "true" : "false") << ","
       << "\"imu_age_sec\":" << imu_age << ","
       << "\"odom_healthy\":" << (odom_healthy ? "true" : "false") << ","
       << "\"odom_age_sec\":" << odom_age
       << "}";

    std_msgs::msg::String msg;
    msg.data = os.str();
    health_pub_->publish(msg);
  }

  std::string cloud_topic_;
  std::string scan_topic_;
  std::string imu_topic_;
  std::string odom_topic_;
  std::string health_topic_;
  std::string target_frame_;

  double tf_timeout_sec_{0.08};
  double health_rate_hz_{10.0};
  double sensor_fresh_timeout_sec_{0.50};
  double scan_time_sec_{0.10};
  LidarProcessorConfig cfg_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr health_timer_;

  bool has_lidar_{false};
  bool has_imu_{false};
  bool has_odom_{false};
  bool tf_ok_{false};
  size_t tf_fail_count_{0};
  double lidar_hz_{0.0};
  ScanProjectionResult last_proj_;

  std::chrono::steady_clock::time_point last_lidar_steady_;
  std::chrono::steady_clock::time_point last_imu_steady_;
  std::chrono::steady_clock::time_point last_odom_steady_;
};

}  // namespace go2edu_sensor_adapter

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2edu_sensor_adapter::LidarProcessorNode>());
  rclcpp::shutdown();
  return 0;
}
