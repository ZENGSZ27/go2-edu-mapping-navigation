#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "go2edu_sim_control/motion_smoother.hpp"

using go2edu_sim_control::AxisConfig;
using go2edu_sim_control::MotionSmoother;
using go2edu_sim_control::MotionSmootherConfig;
using go2edu_sim_control::NonSafetyPauseDetector;
using go2edu_sim_control::PauseDetectorConfig;
using go2edu_sim_control::SafetyHardStopSupervisor;
using go2edu_sim_control::SmootherStepResult;
using go2edu_sim_control::Twist2D;

namespace {

MotionSmootherConfig makeTestConfig() {
  MotionSmootherConfig cfg;
  cfg.deadband_eps = 0.005;
  cfg.vx_min = -0.25;
  cfg.vx_max = 0.42;
  cfg.vy_max = 0.20;
  cfg.wz_max = 0.75;
  cfg.rot_coupling_weight = 0.35;
  cfg.turn_arc_min_linear_ratio = 0.35;
  cfg.turn_arc_gain = 1.2;
  cfg.turn_arc_floor_vx = 0.05;
  cfg.vx_axis = AxisConfig{1.10, 1.60, 6.00};
  cfg.vy_axis = AxisConfig{0.80, 1.20, 4.50};
  cfg.wz_axis = AxisConfig{1.80, 2.40, 10.00};
  cfg.accel_gain = 8.0;
  cfg.feedforward_gain = 0.65;
  cfg.velocity_snap_eps = 0.003;
  cfg.accel_snap_eps = 0.05;
  return cfg;
}

}  // namespace

TEST(MotionSmootherTest, EllipticEnvelopeClampsAndSanitizes) {
  MotionSmoother smoother(makeTestConfig());

  // Pure max forward passes unscaled
  double scale = 0.0;
  auto fwd = smoother.clampElliptic(Twist2D{0.42, 0.0, 0.0}, &scale);
  EXPECT_NEAR(fwd.vx, 0.42, 1e-6);
  EXPECT_NEAR(scale, 1.0, 1e-6);

  // Overshoot & NaN sanitized
  auto bad = smoother.clampElliptic(
      Twist2D{1.5, std::numeric_limits<double>::quiet_NaN(), -2.0}, &scale);
  EXPECT_LE(bad.vx, 0.42 + 1e-6);
  EXPECT_DOUBLE_EQ(bad.vy, 0.0);
  EXPECT_GE(bad.wz, -0.75 - 1e-6);
  EXPECT_LT(scale, 1.0);

  // Backward limit
  auto back = smoother.clampElliptic(Twist2D{-0.80, 0.0, 0.0}, &scale);
  EXPECT_NEAR(back.vx, -0.25, 1e-6);
}

TEST(MotionSmootherTest, TurnArcBlendingPreservesForwardProgress) {
  MotionSmoother smoother(makeTestConfig());

  // Turning while moving forward should preserve positive linear motion (no stop-and-spin)
  auto arc = smoother.applyTurnArcBlending(Twist2D{0.40, 0.0, 0.75});
  EXPECT_GT(arc.vx, 0.05);
  EXPECT_LT(arc.vx, 0.40);

  // Pure spin in place keeps vx == 0
  auto spin = smoother.applyTurnArcBlending(Twist2D{0.0, 0.0, 0.60});
  EXPECT_DOUBLE_EQ(spin.vx, 0.0);
  EXPECT_DOUBLE_EQ(spin.wz, 0.60);
}

TEST(MotionSmootherTest, JerkLimitedSCurveConvergesSmoothly) {
  const auto cfg = makeTestConfig();
  MotionSmoother smoother(cfg);
  const double dt = 0.02;  // 50 Hz

  double prev_a = 0.0;
  SmootherStepResult res;
  for (int i = 0; i < 60; ++i) {
    res = smoother.step(Twist2D{0.40, 0.0, 0.0}, dt, false);
    // Jerk constraint check
    double da = std::abs(res.output_accel.vx - prev_a);
    EXPECT_LE(da, cfg.vx_axis.max_jerk * dt + 1e-5);
    EXPECT_LE(std::abs(res.output_accel.vx), cfg.vx_axis.max_accel + 1e-5);
    prev_a = res.output_accel.vx;
  }
  EXPECT_NEAR(res.output_cmd.vx, 0.40, 0.005);
}

TEST(MotionSmootherTest, TimeoutRampsToZero) {
  MotionSmoother smoother(makeTestConfig());
  const double dt = 0.02;

  for (int i = 0; i < 40; ++i) {
    smoother.step(Twist2D{0.35, 0.0, 0.30}, dt, false);
  }
  EXPECT_GT(smoother.currentVelocity().vx, 0.25);

  SmootherStepResult res;
  for (int i = 0; i < 40; ++i) {
    res = smoother.step(Twist2D{0.35, 0.0, 0.30}, dt, true);
  }
  EXPECT_NEAR(res.output_cmd.vx, 0.0, 1e-3);
  EXPECT_NEAR(res.output_cmd.wz, 0.0, 1e-3);
}

TEST(MotionSmootherTest, ReportsBoundedJerkAndDetectsNonSafetyPause) {
  const auto cfg = makeTestConfig();
  MotionSmoother smoother(cfg);
  const double dt = 0.02;

  auto r = smoother.step(Twist2D{0.40, 0.0, 0.0}, dt, false);
  EXPECT_LE(std::abs(r.output_jerk.vx), cfg.vx_axis.max_jerk + 1e-4);

  PauseDetectorConfig pcfg;
  pcfg.moving_speed_eps = 0.05;
  pcfg.zero_cmd_eps = 0.01;
  pcfg.min_pause_duration_sec = 0.20;
  pcfg.active_nav_window_sec = 3.0;
  NonSafetyPauseDetector detector(pcfg);

  // Robot moving -> no pause
  auto pm = detector.update(Twist2D{0.30, 0.0, 0.0}, 0.1, true);
  EXPECT_FALSE(pm.pause_active);
  EXPECT_EQ(pm.pause_count, 0);

  // Safety stop -> NOT counted as non-safety pause
  pm = detector.update(Twist2D{0.0, 0.0, 0.0}, 0.3, false);
  EXPECT_FALSE(pm.pause_active);
  EXPECT_EQ(pm.pause_count, 0);

  // Resume moving, then stop while safety allows motion -> detected as non-safety pause
  detector.update(Twist2D{0.30, 0.0, 0.0}, 0.1, true);
  pm = detector.update(Twist2D{0.0, 0.0, 0.0}, 0.25, true);
  EXPECT_TRUE(pm.pause_active);
  EXPECT_EQ(pm.pause_count, 1);
  EXPECT_GT(pm.total_pause_sec, 0.20);
}

TEST(MotionSmootherTest, HardStopSupervisorEnforcesEstopLatchSensorAndTimeouts) {
  SafetyHardStopSupervisor sup;
  const double s_to = 0.40;
  const double c_to = 0.40;

  // Before safety/cmd arrive: hard stopped
  EXPECT_TRUE(sup.evaluate(1.0, true, s_to, c_to).hard_stop);

  // Valid safety + command arrives -> allows motion
  EXPECT_FALSE(sup.onSafetyMessage("NORMAL", false, true, 1.0, true, s_to, c_to));
  sup.onCommandMessage(1.02, true, s_to);
  auto st = sup.evaluate(1.04, true, s_to, c_to);
  EXPECT_FALSE(st.hard_stop);

  // Explicit ESTOP immediately latches and hard stops
  EXPECT_TRUE(sup.onSafetyMessage("ESTOP", true, true, 1.10, true, s_to, c_to));
  st = sup.evaluate(1.12, true, s_to, c_to);
  EXPECT_TRUE(st.hard_stop);
  EXPECT_TRUE(st.estop_latched);

  // Stale command arriving while ESTOP is latched does NOT unlock
  sup.onCommandMessage(1.15, true, s_to);
  EXPECT_TRUE(sup.evaluate(1.16, true, s_to, c_to).estop_latched);

  // Release with stale sensor_fresh=false MUST keep latched
  sup.onSafetyMessage("NORMAL", false, false, 1.20, true, s_to, c_to);
  EXPECT_TRUE(sup.evaluate(1.22, true, s_to, c_to).hard_stop);

  // Release with valid sensor_fresh=true clears estop_latched, but STILL awaits fresh cmd
  sup.onSafetyMessage("NORMAL", false, true, 1.30, true, s_to, c_to);
  st = sup.evaluate(1.32, true, s_to, c_to);
  EXPECT_FALSE(st.estop_latched);
  EXPECT_TRUE(st.hard_stop);
  EXPECT_TRUE(st.await_fresh_cmd);

  // Brand new command after release unlocks motion
  sup.onCommandMessage(1.35, true, s_to);
  st = sup.evaluate(1.36, true, s_to, c_to);
  EXPECT_FALSE(st.hard_stop);

  // Safety status timeout -> hard stop
  st = sup.evaluate(1.85, true, s_to, c_to);
  EXPECT_TRUE(st.hard_stop);
  EXPECT_EQ(st.reason, "SAFETY_TIMEOUT");

  // Re-establish safety then expire cmd while safety remains fresh -> CMD_TIMEOUT
  sup.onSafetyMessage("NORMAL", false, true, 1.90, true, s_to, c_to);
  sup.onCommandMessage(1.92, true, s_to);
  EXPECT_FALSE(sup.evaluate(1.94, true, s_to, c_to).hard_stop);
  sup.onSafetyMessage("NORMAL", false, true, 2.20, true, s_to, c_to);
  st = sup.evaluate(2.40, true, s_to, c_to);
  EXPECT_TRUE(st.hard_stop);
  EXPECT_EQ(st.reason, "CMD_TIMEOUT");

  // SnapZeroAxes immediately zeroes blocked forward axis while preserving yaw
  MotionSmoother sm(makeTestConfig());
  for (int i = 0; i < 20; ++i) {
    sm.step(Twist2D{0.35, 0.0, 0.40}, 0.02, false);
  }
  EXPECT_GT(sm.currentVelocity().vx, 0.10);
  EXPECT_GT(sm.currentVelocity().wz, 0.10);
  sm.snapZeroAxes(true, false, false);
  EXPECT_DOUBLE_EQ(sm.currentVelocity().vx, 0.0);
  EXPECT_GT(sm.currentVelocity().wz, 0.10);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
