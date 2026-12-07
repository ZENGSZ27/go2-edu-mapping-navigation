#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "go2edu_sensor_adapter/obstacle_tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace go2edu_sensor_adapter {

class DynamicObstacleTrackerNode : public rclcpp::Node {
 public:
  DynamicObstacleTrackerNode() : Node("dynamic_obstacle_tracker_node") {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/go2edu/lidar/points");
    markers_topic_ =
        declare_parameter<std::string>("markers_topic", "/go2edu/obstacles/dynamic");
    info_topic_ =
        declare_parameter<std::string>("info_topic", "/go2edu/obstacles/dynamic_info");
    predicted_cloud_topic_ = declare_parameter<std::string>(
        "predicted_cloud_topic", "/go2edu/obstacles/tracker_predicted_cloud");
    body_frame_ = declare_parameter<std::string>("body_frame", "base_footprint");
    tracking_frame_ = declare_parameter<std::string>("tracking_frame", "odom");
    use_tracking_frame_tf_ = declare_parameter<bool>("use_tracking_frame_tf", true);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.08);

    body_box_half_x_ = declare_parameter<double>("body_box_half_x", 0.42);
    body_box_half_y_ = declare_parameter<double>("body_box_half_y", 0.26);
    z_min_ = declare_parameter<double>("z_min", 0.12);
    z_max_ = declare_parameter<double>("z_max", 0.90);
    range_min_ = declare_parameter<double>("range_min", 0.15);
    range_max_ = declare_parameter<double>("range_max", 10.0);

    TrackerConfig tcfg;
    tcfg.voxel_size_m = declare_parameter<double>("voxel_size_m", 0.08);
    tcfg.cluster_tolerance_m = declare_parameter<double>("cluster_tolerance_m", 0.35);
    tcfg.min_cluster_points = declare_parameter<int>("min_cluster_points", 3);
    tcfg.max_cluster_points = declare_parameter<int>("max_cluster_points", 200);
    tcfg.max_cluster_extent_m = declare_parameter<double>("max_cluster_extent_m", 1.60);
    tcfg.track_assoc_dist_m = declare_parameter<double>("track_assoc_dist_m", 0.80);
    tcfg.track_timeout_sec = declare_parameter<double>("track_timeout_sec", 0.60);
    tcfg.velocity_ema_alpha = declare_parameter<double>("velocity_ema_alpha", 0.55);
    tcfg.min_track_hits = declare_parameter<int>("min_track_hits", 3);
    tcfg.min_moving_speed_mps = declare_parameter<double>("min_moving_speed_mps", 0.18);
    tcfg.max_obstacle_speed_mps = declare_parameter<double>("max_obstacle_speed_mps", 3.00);
    marker_lifetime_sec_ = declare_parameter<double>("marker_lifetime_sec", 0.30);
    prediction_horizon_sec_ = declare_parameter<double>("prediction_horizon_sec", 1.20);
    prediction_steps_ = declare_parameter<int>("prediction_steps", 3);
    prediction_z_m_ = declare_parameter<double>("prediction_z_m", 0.40);

    tracker_cfg_ = tcfg;
    tracker_ = std::make_unique<ObstacleTracker>(tcfg);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        markers_topic_, rclcpp::QoS(10).reliable());
    info_pub_ = create_publisher<std_msgs::msg::String>(
        info_topic_, rclcpp::QoS(10).reliable());
    pred_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        predicted_cloud_topic_, rclcpp::QoS(10).reliable());

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DynamicObstacleTrackerNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
        get_logger(),
        "dynamic_obstacle_tracker_node started: %s -> %s / %s",
        cloud_topic_.c_str(), markers_topic_.c_str(), info_topic_.c_str());
  }

 private:
  bool lookupTransformWithFallback(
      const std::string& target,
      const std::string& source,
      const rclcpp::Time& stamp,
      geometry_msgs::msg::TransformStamped& out_tf) {
    try {
      if (tf_buffer_->canTransform(
              target, source, stamp, tf2::durationFromSec(tf_timeout_sec_))) {
        out_tf = tf_buffer_->lookupTransform(target, source, stamp);
      } else {
        out_tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
      }
      return true;
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    sensor_msgs::msg::PointCloud2 body_cloud;
    if (msg->header.frame_id == body_frame_) {
      body_cloud = *msg;
    } else {
      geometry_msgs::msg::TransformStamped tf_body;
      if (!lookupTransformWithFallback(body_frame_, msg->header.frame_id, msg->header.stamp, tf_body)) {
        return;
      }
      tf2::doTransform(*msg, body_cloud, tf_body);
    }

    std::vector<Point3f> body_points;
    body_points.reserve(static_cast<size_t>(body_cloud.width) * body_cloud.height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(body_cloud, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(body_cloud, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(body_cloud, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        const float x = *iter_x;
        const float y = *iter_y;
        const float z = *iter_z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        if (std::abs(x) < body_box_half_x_ && std::abs(y) < body_box_half_y_) continue;
        if (z < z_min_ || z > z_max_) continue;
        const double r = std::hypot(static_cast<double>(x), static_cast<double>(y));
        if (r < range_min_ || r > range_max_) continue;
        body_points.push_back(Point3f{x, y, z});
      }
    } catch (const std::exception&) {
      return;
    }

    std::string active_frame = body_frame_;
    std::vector<Point3f> track_points;
    geometry_msgs::msg::TransformStamped tf_track;
    if (use_tracking_frame_tf_ && tracking_frame_ != body_frame_ &&
        lookupTransformWithFallback(tracking_frame_, body_frame_, msg->header.stamp, tf_track)) {
      active_frame = tracking_frame_;
      track_points.reserve(body_points.size());
      for (const auto& pt : body_points) {
        geometry_msgs::msg::PointStamped pin, pout;
        pin.point.x = pt.x;
        pin.point.y = pt.y;
        pin.point.z = pt.z;
        tf2::doTransform(pin, pout, tf_track);
        track_points.push_back(Point3f{
            static_cast<float>(pout.point.x),
            static_cast<float>(pout.point.y),
            static_cast<float>(pout.point.z)});
      }
    } else {
      track_points = std::move(body_points);
    }

    const double stamp_sec = rclcpp::Time(msg->header.stamp).seconds();
    const double eff_stamp = (stamp_sec > 0.0) ? stamp_sec : this->now().seconds();

    const std::vector<Cluster> clusters = clusterObstaclesXY(track_points, tracker_cfg_);
    tracker_->update(clusters, eff_stamp);
    const auto& tracks = tracker_->tracks();

    publishMarkersAndInfo(active_frame, msg->header.stamp, eff_stamp, clusters.size(), tracks);
  }

  void publishMarkersAndInfo(
      const std::string& frame_id,
      const builtin_interfaces::msg::Time& stamp,
      double stamp_sec,
      size_t cluster_count,
      const std::vector<ObstacleTrack>& tracks) {
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header.frame_id = frame_id;
    clear_marker.header.stamp = stamp;
    clear_marker.ns = "dynamic_obstacles";
    clear_marker.id = 0;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(clear_marker);

    size_t moving_count = 0;
    std::ostringstream json;
    json << std::fixed << std::setprecision(4)
         << "{"
         << "\"frame_id\":\"" << frame_id << "\","
         << "\"stamp_sec\":" << stamp_sec << ","
         << "\"cluster_count\":" << cluster_count << ","
         << "\"track_count\":" << tracks.size() << ","
         << "\"obstacles\":[";

    bool first_json = true;
    for (const auto& tr : tracks) {
      const double speed = std::hypot(tr.vx, tr.vy);
      if (tr.is_moving) {
        ++moving_count;
      }

      if (!first_json) json << ",";
      first_json = false;
      json << "{"
           << "\"id\":" << tr.id << ","
           << "\"x\":" << tr.x << ","
           << "\"y\":" << tr.y << ","
           << "\"vx\":" << tr.vx << ","
           << "\"vy\":" << tr.vy << ","
           << "\"speed\":" << speed << ","
           << "\"radius\":" << tr.radius << ","
           << "\"hits\":" << tr.hits << ","
           << "\"is_moving\":" << (tr.is_moving ? "true" : "false")
           << "}";

      if (!tr.is_moving) {
        continue;
      }

      visualization_msgs::msg::Marker cyl;
      cyl.header.frame_id = frame_id;
      cyl.header.stamp = stamp;
      cyl.ns = "dynamic_obstacles";
      cyl.id = tr.id * 2;
      cyl.type = visualization_msgs::msg::Marker::CYLINDER;
      cyl.action = visualization_msgs::msg::Marker::ADD;
      cyl.pose.position.x = tr.x;
      cyl.pose.position.y = tr.y;
      cyl.pose.position.z = tr.z;
      cyl.pose.orientation.w = 1.0;
      cyl.scale.x = std::max(0.2, tr.radius * 2.0);
      cyl.scale.y = std::max(0.2, tr.radius * 2.0);
      cyl.scale.z = std::max(0.3, tr.size_z);
      cyl.color.r = 1.0f;
      cyl.color.g = 0.35f;
      cyl.color.b = 0.05f;
      cyl.color.a = 0.75f;
      cyl.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_sec_);
      ma.markers.push_back(cyl);

      visualization_msgs::msg::Marker arrow;
      arrow.header.frame_id = frame_id;
      arrow.header.stamp = stamp;
      arrow.ns = "dynamic_obstacles_vel";
      arrow.id = tr.id * 2 + 1;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p0, p1;
      p0.x = tr.x;
      p0.y = tr.y;
      p0.z = tr.z + 0.3;
      p1.x = tr.x + tr.vx;
      p1.y = tr.y + tr.vy;
      p1.z = tr.z + 0.3;
      arrow.points.push_back(p0);
      arrow.points.push_back(p1);
      arrow.scale.x = 0.05;
      arrow.scale.y = 0.10;
      arrow.scale.z = 0.12;
      arrow.color.r = 1.0f;
      arrow.color.g = 0.90f;
      arrow.color.b = 0.10f;
      arrow.color.a = 0.95f;
      arrow.lifetime = rclcpp::Duration::from_seconds(marker_lifetime_sec_);
      ma.markers.push_back(arrow);
    }

    json << "],\"moving_count\":" << moving_count << "}";

    markers_pub_->publish(ma);
    std_msgs::msg::String info_msg;
    info_msg.data = json.str();
    info_pub_->publish(info_msg);
    publishPredictedCloud(frame_id, stamp, tracks);
  }

  void publishPredictedCloud(
      const std::string& frame_id,
      const builtin_interfaces::msg::Time& stamp,
      const std::vector<ObstacleTrack>& tracks) {
    std::vector<Point3f> pred_pts;
    const int steps = std::max(1, prediction_steps_);
    const double dt_step = prediction_horizon_sec_ / static_cast<double>(steps);
    constexpr double kTwoPi = 6.283185307179586;

    for (const auto& tr : tracks) {
      if (!tr.is_moving) continue;
      for (int s = 1; s <= steps; ++s) {
        const double t = dt_step * static_cast<double>(s);
        const double px = tr.x + tr.vx * t;
        const double py = tr.y + tr.vy * t;
        pred_pts.push_back(Point3f{
            static_cast<float>(px),
            static_cast<float>(py),
            static_cast<float>(prediction_z_m_)});
        for (int k = 0; k < 6; ++k) {
          const double ang = kTwoPi * static_cast<double>(k) / 6.0;
          pred_pts.push_back(Point3f{
              static_cast<float>(px + tr.radius * std::cos(ang)),
              static_cast<float>(py + tr.radius * std::sin(ang)),
              static_cast<float>(prediction_z_m_)});
        }
      }
    }

    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = frame_id;
    cloud.header.stamp = stamp;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(pred_pts.size());
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pred_pts.size());

    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");
    for (const auto& p : pred_pts) {
      *ix = p.x;
      *iy = p.y;
      *iz = p.z;
      ++ix;
      ++iy;
      ++iz;
    }
    pred_cloud_pub_->publish(cloud);
  }

  std::string cloud_topic_;
  std::string markers_topic_;
  std::string info_topic_;
  std::string predicted_cloud_topic_;
  std::string body_frame_;
  std::string tracking_frame_;
  bool use_tracking_frame_tf_{true};
  double tf_timeout_sec_{0.08};
  double body_box_half_x_{0.42};
  double body_box_half_y_{0.26};
  double z_min_{0.12};
  double z_max_{0.90};
  double range_min_{0.15};
  double range_max_{10.0};
  double marker_lifetime_sec_{0.30};
  double prediction_horizon_sec_{1.20};
  int prediction_steps_{3};
  double prediction_z_m_{0.40};

  TrackerConfig tracker_cfg_;
  std::unique_ptr<ObstacleTracker> tracker_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pred_cloud_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

}  // namespace go2edu_sensor_adapter

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2edu_sensor_adapter::DynamicObstacleTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
