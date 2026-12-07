#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace go2edu_sensor_adapter {

struct Point3f {
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
};

struct LidarProcessorConfig {
  double body_box_half_x{0.0};
  double body_box_half_y{0.0};
  double z_min{0.0};
  double z_max{0.0};
  int num_rays{360};
  double range_min{0.0};
  double range_max{0.0};
  bool outlier_filter_enabled{true};
  double outlier_radius_m{0.0};
  int outlier_min_neighbors{0};
};

struct ScanProjectionResult {
  std::vector<float> ranges;
  std::vector<Point3f> filtered_points;
  size_t raw_count{0};
  size_t slice_box_count{0};
  size_t outlier_rejected_count{0};
  size_t valid_rays{0};
};

namespace detail {
inline int64_t packCell(int gx, int gy) {
  return (static_cast<int64_t>(gx) << 32) ^ static_cast<uint32_t>(gy);
}
}  // namespace detail

/**
 * @brief Filter 3D points (body box, height slice, range, 2D spatial outlier)
 *        and project into a 360-degree planar LaserScan.
 */
inline ScanProjectionResult processPointsToScan(
    const std::vector<Point3f>& points,
    const LidarProcessorConfig& cfg) {
  ScanProjectionResult res;
  res.raw_count = points.size();

  const int rays = std::max(1, cfg.num_rays);
  const float inf = std::numeric_limits<float>::infinity();
  res.ranges.assign(static_cast<size_t>(rays), inf);

  std::vector<Point3f> candidates;
  candidates.reserve(points.size());

  for (const auto& pt : points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    if (std::abs(pt.x) < cfg.body_box_half_x &&
        std::abs(pt.y) < cfg.body_box_half_y) {
      continue;
    }
    if (pt.z < cfg.z_min || pt.z > cfg.z_max) {
      continue;
    }
    const double r = std::hypot(static_cast<double>(pt.x), static_cast<double>(pt.y));
    if (r < cfg.range_min || r > cfg.range_max) {
      continue;
    }
    candidates.push_back(pt);
  }
  res.slice_box_count = candidates.size();

  if (cfg.outlier_filter_enabled && cfg.outlier_min_neighbors > 0 &&
      cfg.outlier_radius_m > 1e-6 && !candidates.empty()) {
    const double cell_size = cfg.outlier_radius_m;
    const double r2_lim = cfg.outlier_radius_m * cfg.outlier_radius_m;
    std::unordered_map<int64_t, std::vector<size_t>> grid;
    grid.reserve(candidates.size());

    for (size_t i = 0; i < candidates.size(); ++i) {
      const int gx = static_cast<int>(std::floor(candidates[i].x / cell_size));
      const int gy = static_cast<int>(std::floor(candidates[i].y / cell_size));
      grid[detail::packCell(gx, gy)].push_back(i);
    }

    res.filtered_points.reserve(candidates.size());
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto& p = candidates[i];
      const int gx = static_cast<int>(std::floor(p.x / cell_size));
      const int gy = static_cast<int>(std::floor(p.y / cell_size));
      int neighbors = 0;
      for (int dx = -1; dx <= 1 && neighbors < cfg.outlier_min_neighbors; ++dx) {
        for (int dy = -1; dy <= 1 && neighbors < cfg.outlier_min_neighbors; ++dy) {
          auto it = grid.find(detail::packCell(gx + dx, gy + dy));
          if (it == grid.end()) continue;
          for (size_t j : it->second) {
            if (j == i) continue;
            const double ddx = static_cast<double>(candidates[j].x - p.x);
            const double ddy = static_cast<double>(candidates[j].y - p.y);
            if (ddx * ddx + ddy * ddy <= r2_lim) {
              ++neighbors;
              if (neighbors >= cfg.outlier_min_neighbors) break;
            }
          }
        }
      }
      if (neighbors >= cfg.outlier_min_neighbors) {
        res.filtered_points.push_back(p);
      } else {
        ++res.outlier_rejected_count;
      }
    }
  } else {
    res.filtered_points = std::move(candidates);
  }

  constexpr double kPi = 3.14159265358979323846;
  const double angle_min = -kPi;
  const double angle_inc = (2.0 * kPi) / static_cast<double>(rays);

  for (const auto& pt : res.filtered_points) {
    const double r = std::hypot(static_cast<double>(pt.x), static_cast<double>(pt.y));
    const double angle = std::atan2(static_cast<double>(pt.y), static_cast<double>(pt.x));
    int idx = static_cast<int>(std::floor((angle - angle_min) / angle_inc + 0.5));
    idx = ((idx % rays) + rays) % rays;
    if (static_cast<float>(r) < res.ranges[static_cast<size_t>(idx)]) {
      res.ranges[static_cast<size_t>(idx)] = static_cast<float>(r);
    }
  }

  for (float rng : res.ranges) {
    if (std::isfinite(rng)) {
      ++res.valid_rays;
    }
  }
  return res;
}

}  // namespace go2edu_sensor_adapter
