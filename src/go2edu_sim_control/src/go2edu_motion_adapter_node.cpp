#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "go2edu_sim_control/motion_smoother.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace go2edu_sim_control {

class MotionAdapterNode : public rclcpp::Node {
 public:
  MotionAdapterNode() : Node("go2edu_motion_adapter") {
    input_topic_ = declare_parameter<std::string>("input_topic", "/go2edu/cmd_vel_backend");
    upstream_cmd_topic_ =
        declare_parameter<std::string>("upstream_cmd_topic", "/cmd_vel_monitored");
    output_topic_ = declare_parameter<std::string>("output_topic", "/cmd_vel");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    safety_status_topic_ =
        declare_parameter<std::string>("safety_status_topic", "/go2edu/safety/status");
    diagnostics_topic_ =
        declare_parameter<std::string>("diagnostics_topic", "/go2edu/motion/diagnostics");

    control_rate_hz_ = declare_parameter<double>("control_rate_hz", 50.0);
    diagnostics_rate_hz_ = declare_parameter<double>("diagnostics_rate_hz", 10.0);
    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 0.40);
    hard_timeout_sec_ = declare_parameter<double>("hard_timeout_sec", 1.50);
    require_safety_status_ = declare_parameter<bool>("require_safety_status", true);
    safety_timeout_sec_ = declare_parameter<double>("safety_timeout_sec", 0.40);

    MotionSmootherConfig cfg;
    cfg.deadband_eps = declare_parameter<double>("deadband_eps", 0.005);
    cfg.vx_min = declare_parameter<double>("vx_min", -0.25);
    cfg.vx_max = declare_parameter<double>("vx_max", 0.42);
    cfg.vy_max = declare_parameter<double>("vy_max", 0.20);
    cfg.wz_max = declare_parameter<double>("wz_max", 0.75);
    cfg.rot_coupling_weight = declare_parameter<double>("rot_coupling_weight", 0.35);

    cfg.turn_arc_min_linear_ratio =
        declare_parameter<double>("turn_arc_min_linear_ratio", 0.35);
    cfg.turn_arc_gain = declare_parameter<double>("turn_arc_gain", 1.2);
    cfg.turn_arc_floor_vx = declare_parameter<double>("turn_arc_floor_vx", 0.05);

    cfg.vx_axis.max_accel = declare_parameter<double>("max_accel_vx", 1.10);
    cfg.vx_axis.max_decel = declare_parameter<double>("max_decel_vx", 1.60);
    cfg.vx_axis.max_jerk = declare_parameter<double>("max_jerk_vx", 6.00);

    cfg.vy_axis.max_accel = declare_parameter<double>("max_accel_vy", 0.80);
    cfg.vy_axis.max_decel = declare_parameter<double>("max_decel_vy", 1.20);
    cfg.vy_axis.max_jerk = declare_parameter<double>("max_jerk_vy", 4.50);

    cfg.wz_axis.max_accel = declare_parameter<double>("max_accel_wz", 1.80);
    cfg.wz_axis.max_decel = declare_parameter<double>("max_decel_wz", 2.40);
    cfg.wz_axis.max_jerk = declare_parameter<double>("max_jerk_wz", 10.00);

    cfg.accel_gain = declare_parameter<double>("accel_gain", 8.0);
    cfg.feedforward_gain = declare_parameter<double>("feedforward_gain", 0.65);
    cfg.velocity_snap_eps = declare_parameter<double>("velocity_snap_eps", 0.003);
    cfg.accel_snap_eps = declare_parameter<double>("accel_snap_eps", 0.05);

    PauseDetectorConfig pcfg;
    pcfg.moving_speed_eps = declare_parameter<double>("pause_moving_speed_mps", 0.05);
    pcfg.zero_cmd_eps = declare_parameter<double>("pause_zero_cmd_eps", 0.01);
    pcfg.min_pause_duration_sec = declare_parameter<double>("pause_min_duration_sec", 0.25);
    pcfg.active_nav_window_sec = declare_parameter<double>("active_nav_window_sec", 3.00);

    odom_kin_alpha_ = declare_parameter<double>("odom_kinematics_ema_alpha", 0.35);
    pipeline_latency_window_sec_ =
        declare_parameter<double>("pipeline_latency_window_sec", 0.50);

    smoother_ = std::make_unique<MotionSmoother>(cfg);
    pause_detector_ = std::make_unique<NonSafetyPauseDetector>(pcfg);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic_, 10);
    diag_pub_ = create_publisher<std_msgs::msg::String>(diagnostics_topic_, 10);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        input_topic_, 10,
        std::bind(&MotionAdapterNode::cmdCallback, this, std::placeholders::_1));
    if (!upstream_cmd_topic_.empty() && upstream_cmd_topic_ != input_topic_) {
      upstream_cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
          upstream_cmd_topic_, 10,
          std::bind(&MotionAdapterNode::upstreamCmdCallback, this, std::placeholders::_1));
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 10,
        std::bind(&MotionAdapterNode::odomCallback, this, std::placeholders::_1));
    safety_sub_ = create_subscription<std_msgs::msg::String>(
        safety_status_topic_, 10,
        std::bind(&MotionAdapterNode::safetyCallback, this, std::placeholders::_1));

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_hz_));
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&MotionAdapterNode::controlStep, this));

    last_step_steady_ = std::chrono::steady_clock::now();
    last_diag_steady_ = last_step_steady_;

    RCLCPP_INFO(
        get_logger(),
        "go2edu_motion_adapter started at %.1fHz: %s -> %s (vx:[%.2f,%.2f], vy:%.2f, wz:%.2f)",
        control_rate_hz_, input_topic_.c_str(), output_topic_.c_str(),
        cfg.vx_min, cfg.vx_max, cfg.vy_max, cfg.wz_max);
  }

 private:
  void upstreamCmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr) {
    last_upstream_steady_ = std::chrono::steady_clock::now();
    has_upstream_ = true;
  }

  static double steadySec(const std::chrono::steady_clock::time_point& tp) {
    return std::chrono::duration<double>(tp.time_since_epoch()).count();
  }

  static std::string extractJsonString(const std::string& json, const std::string& field) {
    const std::string key = "\"" + field + "\"";
    size_t pos = json.find(key);
    if (pos == std::string::npos) return "";
    pos = json.find(':', pos + key.size());
    if (pos == std::string::npos) return "";
    const size_t q1 = json.find('"', pos + 1);
    if (q1 == std::string::npos) return "";
    const size_t q2 = json.find('"', q1 + 1);
    if (q2 == std::string::npos || q2 <= q1) return "";
    return json.substr(q1 + 1, q2 - q1 - 1);
  }

  static bool extractJsonBool(
      const std::string& json, const std::string& field, bool default_val) {
    const std::string key = "\"" + field + "\"";
    size_t pos = json.find(key);
    if (pos == std::string::npos) return default_val;
    pos = json.find(':', pos + key.size());
    if (pos == std::string::npos) return default_val;
    while (pos + 1 < json.size() && (json[pos + 1] == ' ' || json[pos + 1] == '\t')) {
      ++pos;
    }
    if (json.compare(pos + 1, 4, "true") == 0) return true;
    if (json.compare(pos + 1, 5, "false") == 0) return false;
    return default_val;
  }

  void publishZeroTwistImmediate() {
    geometry_msgs::msg::Twist zero_msg;
    cmd_pub_->publish(zero_msg);
  }

  void cmdCallback(const geometry_msgs::msg::Twist::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    const double now_sec = steadySec(now_steady);
    if (has_cmd_) {
      const double interval_ms =
          std::chrono::duration<double>(now_steady - last_cmd_steady_).count() * 1000.0;
      cmd_interval_ms_ =
          (cmd_interval_ms_ <= 0.0) ? interval_ms : (0.7 * cmd_interval_ms_ + 0.3 * interval_ms);
    }
    if (has_upstream_) {
      const double pipe_sec =
          std::chrono::duration<double>(now_steady - last_upstream_steady_).count();
      if (pipe_sec >= 0.0 && pipe_sec <= pipeline_latency_window_sec_) {
        const double pipe_ms = pipe_sec * 1000.0;
        pipeline_latency_ms_ =
            (pipeline_latency_ms_ <= 0.0) ? pipe_ms : (0.7 * pipeline_latency_ms_ + 0.3 * pipe_ms);
      }
    }
    supervisor_.onCommandMessage(now_sec, require_safety_status_, safety_timeout_sec_);
    const HardStopStatus hs = supervisor_.evaluate(
        now_sec, require_safety_status_, safety_timeout_sec_, cmd_timeout_sec_);
    if (hs.hard_stop) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
    } else {
      raw_target_.vx = msg->linear.x;
      raw_target_.vy = msg->linear.y;
      raw_target_.wz = msg->angular.z;
    }
    last_cmd_steady_ = now_steady;
    has_cmd_ = true;
  }

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    const Twist2D curr{
        msg->twist.twist.linear.x,
        msg->twist.twist.linear.y,
        msg->twist.twist.angular.z};

    if (has_odom_) {
      const double dt = std::chrono::duration<double>(now_steady - last_odom_steady_).count();
      if (dt > 1e-3 && dt < 0.5) {
        const double a = std::clamp(odom_kin_alpha_, 0.05, 1.0);
        const Twist2D inst_accel{
            (curr.vx - odom_actual_.vx) / dt,
            (curr.vy - odom_actual_.vy) / dt,
            (curr.wz - odom_actual_.wz) / dt};
        const Twist2D next_accel{
            a * inst_accel.vx + (1.0 - a) * odom_accel_.vx,
            a * inst_accel.vy + (1.0 - a) * odom_accel_.vy,
            a * inst_accel.wz + (1.0 - a) * odom_accel_.wz};
        const Twist2D inst_jerk{
            (next_accel.vx - odom_accel_.vx) / dt,
            (next_accel.vy - odom_accel_.vy) / dt,
            (next_accel.wz - odom_accel_.wz) / dt};
        odom_jerk_.vx = a * inst_jerk.vx + (1.0 - a) * odom_jerk_.vx;
        odom_jerk_.vy = a * inst_jerk.vy + (1.0 - a) * odom_jerk_.vy;
        odom_jerk_.wz = a * inst_jerk.wz + (1.0 - a) * odom_jerk_.wz;
        odom_accel_ = next_accel;
      }
    }

    odom_actual_ = curr;
    last_odom_steady_ = now_steady;
    has_odom_ = true;
  }

  void safetyCallback(const std_msgs::msg::String::ConstSharedPtr msg) {
    const auto now_steady = std::chrono::steady_clock::now();
    const double now_sec = steadySec(now_steady);
    const std::string& data = msg->data;
    const std::string parsed_state = extractJsonString(data, "state");
    if (!parsed_state.empty()) {
      safety_state_ = parsed_state;
      has_safety_ = true;
    }
    const bool estop_active = extractJsonBool(data, "estop_active", safety_state_ == "ESTOP");
    const bool sensor_fresh = extractJsonBool(data, "sensor_fresh", true);

    const bool immediate_stop = supervisor_.onSafetyMessage(
        safety_state_, estop_active, sensor_fresh, now_sec,
        require_safety_status_, safety_timeout_sec_, cmd_timeout_sec_);
    if (immediate_stop) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
      smoother_->reset();
      publishZeroTwistImmediate();
    }
  }

  void controlStep() {
    const auto step_start = std::chrono::steady_clock::now();
    const double now_sec = steadySec(step_start);
    double dt = std::chrono::duration<double>(step_start - last_step_steady_).count();
    last_step_steady_ = step_start;
    if (dt <= 0.0 || dt > 0.25) {
      dt = 1.0 / std::max(1.0, control_rate_hz_);
    }

    double cmd_age = 999.0;
    bool timed_out = true;
    if (has_cmd_) {
      cmd_age = std::chrono::duration<double>(step_start - last_cmd_steady_).count();
      timed_out = (cmd_age > cmd_timeout_sec_);
    }

    const HardStopStatus hs = supervisor_.evaluate(
        now_sec, require_safety_status_, safety_timeout_sec_, cmd_timeout_sec_);

    SmootherStepResult res;
    if (hs.hard_stop) {
      raw_target_ = Twist2D{0.0, 0.0, 0.0};
      smoother_->reset();
      if (hs.reason != "AWAIT_FRESH_CMD" && hs.reason != "NO_CMD") {
        supervisor_.markHardStopped(now_sec);
      }
      res.clamped_target = Twist2D{0.0, 0.0, 0.0};
      res.output_cmd = Twist2D{0.0, 0.0, 0.0};
      res.output_accel = Twist2D{0.0, 0.0, 0.0};
      res.output_jerk = Twist2D{0.0, 0.0, 0.0};
      res.envelope_scale = 1.0;
    } else {
      if (safety_state_ == "OBSTACLE_STOP") {
        const double eps = smoother_->config().deadband_eps;
        smoother_->snapZeroAxes(
            std::abs(raw_target_.vx) <= eps,
            std::abs(raw_target_.vy) <= eps,
            std::abs(raw_target_.wz) <= eps);
      }
      res = smoother_->step(raw_target_, dt, timed_out);
    }

    const bool safety_allows_motion =
        !hs.hard_stop &&
        (!has_safety_ ||
         (safety_state_ == "NORMAL" || safety_state_ == "SLOWDOWN"));
    const PauseMetrics pause_metrics =
        pause_detector_->update(res.output_cmd, dt, safety_allows_motion);

    const double cmd_jerk_norm =
        std::hypot(res.output_jerk.vx, res.output_jerk.vy);
    peak_cmd_jerk_ = std::max(peak_cmd_jerk_, cmd_jerk_norm);

    geometry_msgs::msg::Twist out_msg;
    out_msg.linear.x = res.output_cmd.vx;
    out_msg.linear.y = res.output_cmd.vy;
    out_msg.angular.z = res.output_cmd.wz;
    cmd_pub_->publish(out_msg);

    const auto step_end = std::chrono::steady_clock::now();
    const double step_latency_ms =
        std::chrono::duration<double>(step_end - step_start).count() * 1000.0;

    const double diag_dt =
        std::chrono::duration<double>(step_end - last_diag_steady_).count();
    if (diag_dt >= (1.0 / std::max(1.0, diagnostics_rate_hz_))) {
      last_diag_steady_ = step_end;
      publishDiagnostics(res, timed_out, cmd_age, step_latency_ms, pause_metrics, hs, now_sec);
    }
  }

  void publishDiagnostics(
      const SmootherStepResult& res,
      bool timed_out,
      double cmd_age,
      double step_latency_ms,
      const PauseMetrics& pause_metrics,
      const HardStopStatus& hs,
      double now_sec) {
    const double safety_age_ms =
        supervisor_.hasSafety() ? ((now_sec - supervisor_.lastSafetySec()) * 1000.0) : -1.0;
    const double err_vx = res.output_cmd.vx - odom_actual_.vx;
    const double err_vy = res.output_cmd.vy - odom_actual_.vy;
    const double err_wz = res.output_cmd.wz - odom_actual_.wz;
    const double target_spd = std::hypot(res.output_cmd.vx, res.output_cmd.vy);
    const double actual_spd = std::hypot(odom_actual_.vx, odom_actual_.vy);
    const double speed_err = target_spd - actual_spd;
    const double cmd_age_ms = has_cmd_ ? (cmd_age * 1000.0) : -1.0;

    std::ostringstream os;
    os << std::fixed << std::setprecision(4)
       << "{"
       << "\"stamp_sec\":" << this->now().seconds() << ","
       << "\"timed_out\":" << (timed_out ? "true" : "false") << ","
       << "\"cmd_age_sec\":" << cmd_age << ","
       << "\"cmd_age_ms\":" << cmd_age_ms << ","
       << "\"cmd_interval_ms\":" << cmd_interval_ms_ << ","
       << "\"pipeline_latency_ms\":" << pipeline_latency_ms_ << ","
       << "\"step_latency_ms\":" << step_latency_ms << ","
       << "\"envelope_scale\":" << res.envelope_scale << ","
       << "\"safety_state\":\"" << safety_state_ << "\","
       << "\"hard_stop_active\":" << (hs.hard_stop ? "true" : "false") << ","
       << "\"hard_stop_reason\":\"" << hs.reason << "\","
       << "\"estop_latched\":" << (hs.estop_latched ? "true" : "false") << ","
       << "\"await_fresh_cmd\":" << (hs.await_fresh_cmd ? "true" : "false") << ","
       << "\"safety_age_ms\":" << safety_age_ms << ","
       << "\"non_safety_pause_detected\":" << (pause_metrics.pause_active ? "true" : "false") << ","
       << "\"non_safety_pause_count\":" << pause_metrics.pause_count << ","
       << "\"active_pause_sec\":" << pause_metrics.active_pause_sec << ","
       << "\"total_pause_sec\":" << pause_metrics.total_pause_sec << ","
       << "\"raw_target\":{\"vx\":" << raw_target_.vx
       << ",\"vy\":" << raw_target_.vy << ",\"wz\":" << raw_target_.wz << "},"
       << "\"clamped_target\":{\"vx\":" << res.clamped_target.vx
       << ",\"vy\":" << res.clamped_target.vy << ",\"wz\":" << res.clamped_target.wz << "},"
       << "\"cmd_out\":{\"vx\":" << res.output_cmd.vx
       << ",\"vy\":" << res.output_cmd.vy << ",\"wz\":" << res.output_cmd.wz << "},"
       << "\"accel\":{\"ax\":" << res.output_accel.vx
       << ",\"ay\":" << res.output_accel.vy << ",\"az\":" << res.output_accel.wz << "},"
       << "\"jerk\":{\"jx\":" << res.output_jerk.vx
       << ",\"jy\":" << res.output_jerk.vy << ",\"jz\":" << res.output_jerk.wz
       << ",\"peak_linear\":" << peak_cmd_jerk_ << "},"
       << "\"odom_available\":" << (has_odom_ ? "true" : "false") << ","
       << "\"odom_actual\":{\"vx\":" << odom_actual_.vx
       << ",\"vy\":" << odom_actual_.vy << ",\"wz\":" << odom_actual_.wz << "},"
       << "\"actual_accel\":{\"ax\":" << odom_accel_.vx
       << ",\"ay\":" << odom_accel_.vy << ",\"az\":" << odom_accel_.wz << "},"
       << "\"actual_jerk\":{\"jx\":" << odom_jerk_.vx
       << ",\"jy\":" << odom_jerk_.vy << ",\"jz\":" << odom_jerk_.wz << "},"
       << "\"tracking_error\":{\"vx\":" << err_vx
       << ",\"vy\":" << err_vy << ",\"wz\":" << err_wz
       << ",\"speed_error_mps\":" << speed_err << "}"
       << "}";

    std_msgs::msg::String msg;
    msg.data = os.str();
    diag_pub_->publish(msg);
  }

  std::string input_topic_;
  std::string upstream_cmd_topic_;
  std::string output_topic_;
  std::string odom_topic_;
  std::string safety_status_topic_;
  std::string diagnostics_topic_;
  double control_rate_hz_{50.0};
  double diagnostics_rate_hz_{10.0};
  double cmd_timeout_sec_{0.40};
  double hard_timeout_sec_{1.50};
  bool require_safety_status_{true};
  double safety_timeout_sec_{0.40};
  double odom_kin_alpha_{0.35};
  double pipeline_latency_window_sec_{0.50};

  std::unique_ptr<MotionSmoother> smoother_;
  std::unique_ptr<NonSafetyPauseDetector> pause_detector_;
  SafetyHardStopSupervisor supervisor_;
  Twist2D raw_target_;
  Twist2D odom_actual_;
  Twist2D odom_accel_;
  Twist2D odom_jerk_;
  std::string safety_state_{"UNKNOWN"};
  bool has_cmd_{false};
  bool has_upstream_{false};
  bool has_odom_{false};
  bool has_safety_{false};
  double cmd_interval_ms_{0.0};
  double pipeline_latency_ms_{0.0};
  double peak_cmd_jerk_{0.0};

  std::chrono::steady_clock::time_point last_cmd_steady_;
  std::chrono::steady_clock::time_point last_upstream_steady_;
  std::chrono::steady_clock::time_point last_odom_steady_;
  std::chrono::steady_clock::time_point last_step_steady_;
  std::chrono::steady_clock::time_point last_diag_steady_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr diag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr upstream_cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace go2edu_sim_control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2edu_sim_control::MotionAdapterNode>());
  rclcpp::shutdown();
  return 0;
}
