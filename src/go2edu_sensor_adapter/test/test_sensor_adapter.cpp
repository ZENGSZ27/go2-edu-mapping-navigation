#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <vector>

#include "go2edu_sensor_adapter/lidar_processing.hpp"
#include "go2edu_sensor_adapter/obstacle_tracking.hpp"

using namespace go2edu_sensor_adapter;

namespace {

LidarProcessorConfig makeLidarCfg() {
  LidarProcessorConfig cfg;
  cfg.body_box_half_x = 0.42;
  cfg.body_box_half_y = 0.26;
  cfg.z_min = 0.12;
  cfg.z_max = 0.90;
  cfg.num_rays = 360;
  cfg.range_min = 0.15;
  cfg.range_max = 15.0;
  cfg.outlier_filter_enabled = true;
  cfg.outlier_radius_m = 0.18;
  cfg.outlier_min_neighbors = 1;
  return cfg;
}

TrackerConfig makeTrackerCfg() {
  TrackerConfig cfg;
  cfg.voxel_size_m = 0.08;
  cfg.cluster_tolerance_m = 0.35;
  cfg.min_cluster_points = 3;
  cfg.max_cluster_points = 200;
  cfg.max_cluster_extent_m = 1.60;
  cfg.track_assoc_dist_m = 0.80;
  cfg.track_timeout_sec = 0.60;
  cfg.velocity_ema_alpha = 0.5;
  cfg.min_track_hits = 3;
  cfg.min_moving_speed_mps = 0.12;
  cfg.max_obstacle_speed_mps = 3.00;
  return cfg;
}

}  // namespace

TEST(LidarProcessingTest, RejectsBodyBoxHeightSliceAndOutliers) {
  auto cfg = makeLidarCfg();
  std::vector<Point3f> pts = {
      // Inside body box -> rejected
      {0.20f, 0.10f, 0.30f},
      {-0.30f, -0.20f, 0.30f},
      // Ground / ceiling -> rejected
      {2.0f, 0.0f, 0.05f},
      {2.0f, 0.0f, 1.10f},
      // Isolated outlier -> rejected
      {4.0f, 3.0f, 0.40f},
      // Valid front cluster (2 close points at x=2.0, y=0.0) -> kept
      {2.0f, 0.0f, 0.35f},
      {2.0f, 0.05f, 0.35f},
      // NaN -> rejected
      {std::numeric_limits<float>::quiet_NaN(), 1.0f, 0.4f},
  };

  auto res = processPointsToScan(pts, cfg);
  EXPECT_EQ(res.ranges.size(), 360u);
  EXPECT_EQ(res.filtered_points.size(), 2u);
  EXPECT_EQ(res.outlier_rejected_count, 1u);
  EXPECT_GE(res.valid_rays, 1u);
  // Ray near angle 0 (index 180) should be ~2.0m
  EXPECT_NEAR(res.ranges[180], 2.0f, 0.05f);
}

TEST(ObstacleTrackingTest, ClustersAndTracksMovingObstacleVelocity) {
  auto cfg = makeTrackerCfg();
  ObstacleTracker tracker(cfg);

  // Simulate moving obstacle moving +0.5 m/s in x across 4 frames (dt=0.2s)
  // plus a static pillar at (3.0, 2.0)
  for (int step = 0; step < 4; ++step) {
    const double t = step * 0.2;
    const float mx = static_cast<float>(1.5 + 0.5 * t);
    std::vector<Point3f> pts = {
        {mx, 0.0f, 0.4f},
        {mx + 0.09f, 0.0f, 0.4f},
        {mx, 0.09f, 0.4f},
        {mx + 0.09f, 0.09f, 0.4f},
        {3.0f, 2.0f, 0.5f},
        {3.09f, 2.0f, 0.5f},
        {3.0f, 2.09f, 0.5f},
    };
    auto clusters = clusterObstaclesXY(pts, cfg);
    ASSERT_EQ(clusters.size(), 2u);
    tracker.update(clusters, t);
  }

  const auto& tracks = tracker.tracks();
  ASSERT_EQ(tracks.size(), 2u);

  int moving_count = 0;
  int static_count = 0;
  for (const auto& tr : tracks) {
    if (tr.is_moving) {
      ++moving_count;
      EXPECT_NEAR(tr.vx, 0.5, 0.15);
      EXPECT_NEAR(tr.vy, 0.0, 0.05);
    } else {
      ++static_count;
      EXPECT_NEAR(std::hypot(tr.vx, tr.vy), 0.0, 0.05);
    }
  }
  EXPECT_EQ(moving_count, 1);
  EXPECT_EQ(static_count, 1);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
