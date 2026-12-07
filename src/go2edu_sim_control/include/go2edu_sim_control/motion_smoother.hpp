#pragma once

#include <algorithm>
#include <cmath>
#include <string>

namespace go2edu_sim_control {

struct AxisConfig {
  double max_accel{0.0};
  double max_decel{0.0};
  double max_jerk{0.0};
};

struct MotionSmootherConfig {
  double deadband_eps{0.0};
  double vx_min{0.0};
  double vx_max{0.0};
  double vy_max{0.0};
  double wz_max{0.0};
  double rot_coupling_weight{0.0};

  double turn_arc_min_linear_ratio{0.0};
  double turn_arc_gain{0.0};
  double turn_arc_floor_vx{0.0};

  AxisConfig vx_axis;
  AxisConfig vy_axis;
  AxisConfig wz_axis;

  double accel_gain{0.0};
  double feedforward_gain{0.0};
  double velocity_snap_eps{0.0};
  double accel_snap_eps{0.0};
};

struct Twist2D {
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

struct AxisState {
  double v{0.0};
  double a{0.0};
  double prev_ref{0.0};
  bool has_prev_ref{false};
};

struct SmootherStepResult {
  Twist2D clamped_target;
  Twist2D output_cmd;
  Twist2D output_accel;
  Twist2D output_jerk;
  double envelope_scale{1.0};
};

struct PauseDetectorConfig {
  double moving_speed_eps{0.05};
  double zero_cmd_eps{0.01};
  double min_pause_duration_sec{0.25};
  double active_nav_window_sec{3.00};
};

struct PauseMetrics {
  bool pause_active{false};
  int pause_count{0};
  double active_pause_sec{0.0};
  double total_pause_sec{0.0};
};

/**
 * @brief Detects unintended pauses during active navigation when safety is clear.
 */
class NonSafetyPauseDetector {
 public:
  explicit NonSafetyPauseDetector(const PauseDetectorConfig& cfg) : cfg_(cfg) {}

  void reset() {
    metrics_ = PauseMetrics{};
    time_since_nonzero_sec_ = 999.0;
    zero_dwell_sec_ = 0.0;
    was_moving_ = false;
  }

  PauseMetrics update(
      const Twist2D& cmd_out,
      double dt,
      bool safety_allows_motion) {
    if (dt <= 0.0 || !std::isfinite(dt)) {
      return metrics_;
    }

    const double lin_spd = std::hypot(cmd_out.vx, cmd_out.vy);
    const double motion_mag = std::max(lin_spd, std::abs(cmd_out.wz) * 0.25);

    if (motion_mag >= cfg_.moving_speed_eps) {
      was_moving_ = true;
      time_since_nonzero_sec_ = 0.0;
      zero_dwell_sec_ = 0.0;
      metrics_.pause_active = false;
      metrics_.active_pause_sec = 0.0;
      return metrics_;
    }

    time_since_nonzero_sec_ += dt;
    if (!safety_allows_motion || !was_moving_ ||
        time_since_nonzero_sec_ > cfg_.active_nav_window_sec) {
      zero_dwell_sec_ = 0.0;
      metrics_.pause_active = false;
      metrics_.active_pause_sec = 0.0;
      if (time_since_nonzero_sec_ > cfg_.active_nav_window_sec) {
        was_moving_ = false;
      }
      return metrics_;
    }

    if (motion_mag <= cfg_.zero_cmd_eps) {
      zero_dwell_sec_ += dt;
      if (zero_dwell_sec_ >= cfg_.min_pause_duration_sec) {
        if (!metrics_.pause_active) {
          metrics_.pause_active = true;
          metrics_.pause_count += 1;
          metrics_.active_pause_sec = zero_dwell_sec_;
          metrics_.total_pause_sec += zero_dwell_sec_;
        } else {
          metrics_.active_pause_sec += dt;
          metrics_.total_pause_sec += dt;
        }
      }
    }
    return metrics_;
  }

  const PauseMetrics& metrics() const { return metrics_; }

 private:
  PauseDetectorConfig cfg_;
  PauseMetrics metrics_;
  double time_since_nonzero_sec_{999.0};
  double zero_dwell_sec_{0.0};
  bool was_moving_{false};
};

/**
 * @brief Continuous 50Hz motion smoother for CHAMP quadruped velocity commands.
 *
 * Applies elliptic CHAMP velocity envelope clamping, turn-arc linear speed
 * blending, velocity feedforward, and jerk-limited S-curve acceleration.
 */
class MotionSmoother {
 public:
  explicit MotionSmoother(const MotionSmootherConfig& cfg) : cfg_(cfg) {}

  void setConfig(const MotionSmootherConfig& cfg) { cfg_ = cfg; }
  const MotionSmootherConfig& config() const { return cfg_; }

  void reset() {
    state_x_ = AxisState{};
    state_y_ = AxisState{};
    state_z_ = AxisState{};
  }

  void snapZeroAxes(bool zero_x, bool zero_y, bool zero_z) {
    if (zero_x) state_x_ = AxisState{};
    if (zero_y) state_y_ = AxisState{};
    if (zero_z) state_z_ = AxisState{};
  }

  static double sanitize(double val) {
    return std::isfinite(val) ? val : 0.0;
  }

  /**
   * @brief Clamp Twist2D to asymmetric/elliptic CHAMP velocity bounds.
   */
  Twist2D clampElliptic(const Twist2D& raw, double* out_scale = nullptr) const {
    double vx = std::clamp(sanitize(raw.vx), cfg_.vx_min, cfg_.vx_max);
    double vy = std::clamp(sanitize(raw.vy), -cfg_.vy_max, cfg_.vy_max);
    double wz = std::clamp(sanitize(raw.wz), -cfg_.wz_max, cfg_.wz_max);

    if (std::abs(vx) < cfg_.deadband_eps) vx = 0.0;
    if (std::abs(vy) < cfg_.deadband_eps) vy = 0.0;
    if (std::abs(wz) < cfg_.deadband_eps) wz = 0.0;

    const double vx_denom = (vx >= 0.0) ? std::max(1e-6, cfg_.vx_max)
                                        : std::max(1e-6, std::abs(cfg_.vx_min));
    const double vy_denom = std::max(1e-6, cfg_.vy_max);
    const double wz_denom = std::max(1e-6, cfg_.wz_max);

    const double nx = vx / vx_denom;
    const double ny = vy / vy_denom;
    const double nz = wz / wz_denom;

    const double r2 = nx * nx + ny * ny + cfg_.rot_coupling_weight * nz * nz;
    double scale = 1.0;
    if (r2 > 1.0) {
      scale = 1.0 / std::sqrt(r2);
      vx *= scale;
      vy *= scale;
      wz *= scale;
    }
    if (out_scale) {
      *out_scale = scale;
    }
    return Twist2D{vx, vy, wz};
  }

  /**
   * @brief Blend linear velocity smoothly during turns instead of stop-and-spin.
   */
  Twist2D applyTurnArcBlending(const Twist2D& cmd) const {
    Twist2D out = cmd;
    if (std::abs(cmd.vx) > cfg_.deadband_eps &&
        std::abs(cmd.wz) > cfg_.deadband_eps &&
        cfg_.wz_max > 1e-6) {
      const double wz_norm = std::min(1.0, std::abs(cmd.wz) / cfg_.wz_max);
      const double ratio =
          cfg_.turn_arc_min_linear_ratio +
          (1.0 - cfg_.turn_arc_min_linear_ratio) *
              std::exp(-cfg_.turn_arc_gain * wz_norm * wz_norm);
      double blended_vx = cmd.vx * ratio;
      const double min_floor =
          std::min(std::abs(cmd.vx), cfg_.turn_arc_floor_vx);
      if (std::abs(blended_vx) < min_floor) {
        blended_vx = std::copysign(min_floor, cmd.vx);
      }
      out.vx = blended_vx;
    }
    return out;
  }

  SmootherStepResult step(const Twist2D& raw_target, double dt, bool timed_out) {
    SmootherStepResult result;
    const Twist2D effective_raw = timed_out ? Twist2D{0.0, 0.0, 0.0} : raw_target;

    double env_scale = 1.0;
    const Twist2D clamped = clampElliptic(effective_raw, &env_scale);
    const Twist2D blended = applyTurnArcBlending(clamped);

    result.clamped_target = blended;
    result.envelope_scale = env_scale;

    if (dt <= 0.0 || !std::isfinite(dt)) {
      result.output_cmd = Twist2D{state_x_.v, state_y_.v, state_z_.v};
      result.output_accel = Twist2D{state_x_.a, state_y_.a, state_z_.a};
      return result;
    }

    const double prev_ax = state_x_.a;
    const double prev_ay = state_y_.a;
    const double prev_az = state_z_.a;

    stepAxis(blended.vx, dt, cfg_.vx_axis, state_x_);
    stepAxis(blended.vy, dt, cfg_.vy_axis, state_y_);
    stepAxis(blended.wz, dt, cfg_.wz_axis, state_z_);

    Twist2D out_cmd{state_x_.v, state_y_.v, state_z_.v};
    out_cmd = clampElliptic(out_cmd, nullptr);
    state_x_.v = out_cmd.vx;
    state_y_.v = out_cmd.vy;
    state_z_.v = out_cmd.wz;

    result.output_cmd = out_cmd;
    result.output_accel = Twist2D{state_x_.a, state_y_.a, state_z_.a};
    result.output_jerk = Twist2D{
        (state_x_.a - prev_ax) / dt,
        (state_y_.a - prev_ay) / dt,
        (state_z_.a - prev_az) / dt};
    return result;
  }

  Twist2D currentVelocity() const {
    return Twist2D{state_x_.v, state_y_.v, state_z_.v};
  }

  Twist2D currentAccel() const {
    return Twist2D{state_x_.a, state_y_.a, state_z_.a};
  }

 private:
  void stepAxis(double target_v, double dt, const AxisConfig& ax, AxisState& st) const {
    const double v_err = target_v - st.v;
    const bool decelerating =
        (st.v * v_err < 0.0) ||
        (std::abs(target_v) < std::abs(st.v) && st.v * target_v >= 0.0);
    const double a_lim = decelerating ? ax.max_decel : ax.max_accel;

    if (std::abs(v_err) <= cfg_.velocity_snap_eps &&
        std::abs(st.a) <= cfg_.accel_snap_eps) {
      st.v = target_v;
      st.a = 0.0;
      st.prev_ref = target_v;
      st.has_prev_ref = true;
      return;
    }

    double a_ff = 0.0;
    if (st.has_prev_ref && dt > 1e-6) {
      a_ff = cfg_.feedforward_gain * (target_v - st.prev_ref) / dt;
    }
    st.prev_ref = target_v;
    st.has_prev_ref = true;

    const double a_brake_bound =
        (ax.max_jerk > 0.0) ? std::sqrt(2.0 * ax.max_jerk * std::abs(v_err)) : a_lim;
    const double a_bound = std::min(a_lim, a_brake_bound);
    const double a_des =
        std::clamp(cfg_.accel_gain * v_err + a_ff, -a_bound, a_bound);

    const double max_da = ax.max_jerk * dt;
    const double da = std::clamp(a_des - st.a, -max_da, max_da);
    double a_next = std::clamp(st.a + da, -a_lim, a_lim);
    double v_next = st.v + 0.5 * (st.a + a_next) * dt;

    // Prevent crossing target on final settling step.
    if ((v_err > 0.0 && v_next > target_v) || (v_err < 0.0 && v_next < target_v)) {
      if (std::abs(a_next) <= max_da * 2.0 + cfg_.accel_snap_eps) {
        v_next = target_v;
        a_next = 0.0;
      }
    }

    st.v = v_next;
    st.a = a_next;
  }

  MotionSmootherConfig cfg_;
  AxisState state_x_;
  AxisState state_y_;
  AxisState state_z_;
};

struct HardStopStatus {
  bool hard_stop{true};
  bool estop_latched{false};
  bool await_fresh_cmd{true};
  std::string reason{"INIT"};
};

/**
 * @brief Enforces latched E-stop, sensor staleness, safety status loss, and upstream loss.
 */
class SafetyHardStopSupervisor {
 public:
  HardStopStatus evaluate(
      double now_sec,
      bool require_safety,
      double safety_timeout_sec,
      double cmd_timeout_sec) const {
    if (estop_latched_) {
      return HardStopStatus{true, true, await_fresh_cmd_, "ESTOP_LATCHED"};
    }
    if (require_safety) {
      if (!has_safety_) {
        return HardStopStatus{true, false, await_fresh_cmd_, "SAFETY_UNAVAILABLE"};
      }
      const double safety_age = now_sec - last_safety_sec_;
      if (safety_age > safety_timeout_sec) {
        return HardStopStatus{true, false, await_fresh_cmd_, "SAFETY_TIMEOUT"};
      }
      if (safety_state_ == "SENSOR_TIMEOUT" || !sensor_fresh_) {
        return HardStopStatus{true, false, await_fresh_cmd_, "SENSOR_TIMEOUT"};
      }
    } else if (has_safety_ && (safety_state_ == "SENSOR_TIMEOUT" || !sensor_fresh_)) {
      return HardStopStatus{true, false, await_fresh_cmd_, "SENSOR_TIMEOUT"};
    }

    if (!has_cmd_) {
      return HardStopStatus{true, false, await_fresh_cmd_, "NO_CMD"};
    }
    if ((now_sec - last_cmd_sec_) > cmd_timeout_sec) {
      return HardStopStatus{true, false, await_fresh_cmd_, "CMD_TIMEOUT"};
    }
    if (await_fresh_cmd_) {
      return HardStopStatus{true, false, true, "AWAIT_FRESH_CMD"};
    }
    return HardStopStatus{false, false, false, "OK"};
  }

  bool onSafetyMessage(
      const std::string& state,
      bool estop_active,
      bool sensor_fresh,
      double now_sec,
      bool require_safety,
      double safety_timeout_sec,
      double cmd_timeout_sec) {
    has_safety_ = true;
    last_safety_sec_ = now_sec;
    safety_state_ = state;
    sensor_fresh_ = sensor_fresh;

    if (estop_active || state == "ESTOP") {
      estop_latched_ = true;
      await_fresh_cmd_ = true;
      return true;
    }

    if (state == "SENSOR_TIMEOUT" || !sensor_fresh_) {
      await_fresh_cmd_ = true;
      return true;
    }

    if (estop_latched_) {
      const bool valid_sensor_and_state =
          sensor_fresh_ &&
          (state == "NORMAL" || state == "SLOWDOWN" || state == "CMD_TIMEOUT");
      if (valid_sensor_and_state) {
        estop_latched_ = false;
        await_fresh_cmd_ = true;
        last_stop_clear_sec_ = now_sec;
      }
      return estop_latched_;
    }

    const HardStopStatus st =
        evaluate(now_sec, require_safety, safety_timeout_sec, cmd_timeout_sec);
    if (st.hard_stop && st.reason != "AWAIT_FRESH_CMD" && st.reason != "NO_CMD") {
      await_fresh_cmd_ = true;
      return true;
    }
    return false;
  }

  void onCommandMessage(
      double now_sec,
      bool require_safety,
      double safety_timeout_sec) {
    has_cmd_ = true;
    last_cmd_sec_ = now_sec;

    const bool safety_ok =
        !estop_latched_ &&
        sensor_fresh_ &&
        (!require_safety ||
         (has_safety_ && (now_sec - last_safety_sec_) <= safety_timeout_sec)) &&
        (safety_state_ != "SENSOR_TIMEOUT" && safety_state_ != "ESTOP");

    if (await_fresh_cmd_ && safety_ok && now_sec > last_stop_clear_sec_) {
      await_fresh_cmd_ = false;
    }
  }

  void markHardStopped(double now_sec) {
    await_fresh_cmd_ = true;
    last_stop_clear_sec_ = now_sec;
  }

  bool hasSafety() const { return has_safety_; }
  bool estopLatched() const { return estop_latched_; }
  bool sensorFresh() const { return sensor_fresh_; }
  double lastSafetySec() const { return last_safety_sec_; }
  const std::string& safetyState() const { return safety_state_; }

 private:
  bool has_safety_{false};
  bool has_cmd_{false};
  bool estop_latched_{false};
  bool sensor_fresh_{true};
  bool await_fresh_cmd_{true};
  double last_safety_sec_{0.0};
  double last_cmd_sec_{0.0};
  double last_stop_clear_sec_{0.0};
  std::string safety_state_{"UNKNOWN"};
};

}  // namespace go2edu_sim_control
