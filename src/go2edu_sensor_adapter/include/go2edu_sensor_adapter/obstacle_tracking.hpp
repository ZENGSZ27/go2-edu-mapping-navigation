#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

#include "go2edu_sensor_adapter/lidar_processing.hpp"

namespace go2edu_sensor_adapter {

struct Cluster {
  double cx{0.0};
  double cy{0.0};
  double cz{0.0};
  double size_x{0.0};
  double size_y{0.0};
  double size_z{0.0};
  double radius{0.0};
  size_t point_count{0};
};

struct TrackerConfig {
  double voxel_size_m{0.08};
  double cluster_tolerance_m{0.35};
  int min_cluster_points{3};
  int max_cluster_points{200};
  double max_cluster_extent_m{1.60};

  double track_assoc_dist_m{0.80};
  double track_timeout_sec{0.60};
  double velocity_ema_alpha{0.45};
  int min_track_hits{3};
  double min_moving_speed_mps{0.12};
  double max_obstacle_speed_mps{3.00};
};

struct ObstacleTrack {
  int id{0};
  double birth_x{0.0};
  double birth_y{0.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double vx{0.0};
  double vy{0.0};
  double radius{0.2};
  double size_z{0.4};
  int hits{1};
  double last_seen_sec{0.0};
  bool is_moving{false};
};

/**
 * @brief Voxel-downsample and extract bounded XY Euclidean obstacle clusters.
 */
inline std::vector<Cluster> clusterObstaclesXY(
    const std::vector<Point3f>& points,
    const TrackerConfig& cfg) {
  std::vector<Cluster> clusters;
  if (points.empty()) return clusters;

  std::vector<Point3f> downsampled;
  if (cfg.voxel_size_m > 1e-6) {
    std::unordered_map<int64_t, Point3f> voxels;
    voxels.reserve(points.size());
    for (const auto& pt : points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const int gx = static_cast<int>(std::floor(pt.x / cfg.voxel_size_m));
      const int gy = static_cast<int>(std::floor(pt.y / cfg.voxel_size_m));
      const int64_t key = detail::packCell(gx, gy);
      voxels.try_emplace(key, pt);
    }
    downsampled.reserve(voxels.size());
    for (const auto& kv : voxels) {
      downsampled.push_back(kv.second);
    }
  } else {
    downsampled = points;
  }

  const double tol = std::max(1e-3, cfg.cluster_tolerance_m);
  const double tol2 = tol * tol;
  std::unordered_map<int64_t, std::vector<size_t>> grid;
  grid.reserve(downsampled.size());
  for (size_t i = 0; i < downsampled.size(); ++i) {
    const int gx = static_cast<int>(std::floor(downsampled[i].x / tol));
    const int gy = static_cast<int>(std::floor(downsampled[i].y / tol));
    grid[detail::packCell(gx, gy)].push_back(i);
  }

  std::vector<bool> visited(downsampled.size(), false);
  std::queue<size_t> q;

  for (size_t i = 0; i < downsampled.size(); ++i) {
    if (visited[i]) continue;
    visited[i] = true;
    q.push(i);

    std::vector<size_t> indices;
    while (!q.empty()) {
      const size_t curr = q.front();
      q.pop();
      indices.push_back(curr);

      const auto& p = downsampled[curr];
      const int gx = static_cast<int>(std::floor(p.x / tol));
      const int gy = static_cast<int>(std::floor(p.y / tol));
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          auto it = grid.find(detail::packCell(gx + dx, gy + dy));
          if (it == grid.end()) continue;
          for (size_t nb : it->second) {
            if (visited[nb]) continue;
            const double ddx = static_cast<double>(downsampled[nb].x - p.x);
            const double ddy = static_cast<double>(downsampled[nb].y - p.y);
            if (ddx * ddx + ddy * ddy <= tol2) {
              visited[nb] = true;
              q.push(nb);
            }
          }
        }
      }
    }

    if (static_cast<int>(indices.size()) < cfg.min_cluster_points ||
        static_cast<int>(indices.size()) > cfg.max_cluster_points) {
      continue;
    }

    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    double min_x = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    double min_z = std::numeric_limits<double>::infinity();
    double max_z = -std::numeric_limits<double>::infinity();

    for (size_t idx : indices) {
      const auto& p = downsampled[idx];
      sum_x += p.x;
      sum_y += p.y;
      sum_z += p.z;
      min_x = std::min(min_x, static_cast<double>(p.x));
      max_x = std::max(max_x, static_cast<double>(p.x));
      min_y = std::min(min_y, static_cast<double>(p.y));
      max_y = std::max(max_y, static_cast<double>(p.y));
      min_z = std::min(min_z, static_cast<double>(p.z));
      max_z = std::max(max_z, static_cast<double>(p.z));
    }

    const double sx = max_x - min_x;
    const double sy = max_y - min_y;
    const double sz = max_z - min_z;
    if (sx > cfg.max_cluster_extent_m || sy > cfg.max_cluster_extent_m) {
      continue;
    }

    Cluster c;
    const double n = static_cast<double>(indices.size());
    c.cx = sum_x / n;
    c.cy = sum_y / n;
    c.cz = sum_z / n;
    c.size_x = sx;
    c.size_y = sy;
    c.size_z = sz;
    c.radius = std::max(0.10, 0.5 * std::hypot(sx, sy));
    c.point_count = indices.size();
    clusters.push_back(c);
  }

  return clusters;
}

/**
 * @brief Multi-frame nearest-neighbor obstacle tracker with EMA velocity estimation.
 */
class ObstacleTracker {
 public:
  explicit ObstacleTracker(const TrackerConfig& cfg) : cfg_(cfg) {}

  void update(const std::vector<Cluster>& clusters, double stamp_sec) {
    // Prune stale tracks first
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [&](const ObstacleTrack& t) {
                         return (stamp_sec - t.last_seen_sec) > cfg_.track_timeout_sec;
                       }),
        tracks_.end());

    std::vector<bool> cluster_matched(clusters.size(), false);
    std::vector<bool> track_matched(tracks_.size(), false);

    // Build candidate (distance, track_idx, cluster_idx) pairs sorted ascending
    struct MatchPair {
      double dist;
      size_t track_idx;
      size_t cluster_idx;
    };
    std::vector<MatchPair> pairs;
    pairs.reserve(tracks_.size() * clusters.size());

    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
      const double dt = std::max(0.0, stamp_sec - tracks_[ti].last_seen_sec);
      const double pred_x = tracks_[ti].x + tracks_[ti].vx * dt;
      const double pred_y = tracks_[ti].y + tracks_[ti].vy * dt;
      for (size_t ci = 0; ci < clusters.size(); ++ci) {
        const double d = std::hypot(clusters[ci].cx - pred_x, clusters[ci].cy - pred_y);
        if (d <= cfg_.track_assoc_dist_m) {
          pairs.push_back(MatchPair{d, ti, ci});
        }
      }
    }

    std::sort(pairs.begin(), pairs.end(),
              [](const MatchPair& a, const MatchPair& b) { return a.dist < b.dist; });

    for (const auto& mp : pairs) {
      if (track_matched[mp.track_idx] || cluster_matched[mp.cluster_idx]) {
        continue;
      }
      track_matched[mp.track_idx] = true;
      cluster_matched[mp.cluster_idx] = true;

      auto& tr = tracks_[mp.track_idx];
      const auto& cl = clusters[mp.cluster_idx];
      const double dt = stamp_sec - tr.last_seen_sec;
      if (dt > 1e-3) {
        const double raw_vx = (cl.cx - tr.x) / dt;
        const double raw_vy = (cl.cy - tr.y) / dt;
        const double alpha = std::clamp(cfg_.velocity_ema_alpha, 0.0, 1.0);
        tr.vx = alpha * raw_vx + (1.0 - alpha) * tr.vx;
        tr.vy = alpha * raw_vy + (1.0 - alpha) * tr.vy;

        const double spd = std::hypot(tr.vx, tr.vy);
        if (spd > cfg_.max_obstacle_speed_mps && spd > 1e-6) {
          const double scale = cfg_.max_obstacle_speed_mps / spd;
          tr.vx *= scale;
          tr.vy *= scale;
        }
      }
      tr.x = cl.cx;
      tr.y = cl.cy;
      tr.z = cl.cz;
      tr.radius = cl.radius;
      tr.size_z = std::max(0.20, cl.size_z);
      tr.hits += 1;
      tr.last_seen_sec = stamp_sec;
      const double spd = std::hypot(tr.vx, tr.vy);
      const double net_disp = std::hypot(tr.x - tr.birth_x, tr.y - tr.birth_y);
      tr.is_moving =
          (tr.hits >= cfg_.min_track_hits) &&
          (spd >= cfg_.min_moving_speed_mps) &&
          (net_disp >= 0.20);
    }

    for (size_t ci = 0; ci < clusters.size(); ++ci) {
      if (cluster_matched[ci]) continue;
      ObstacleTrack nt;
      nt.id = next_id_++;
      nt.birth_x = clusters[ci].cx;
      nt.birth_y = clusters[ci].cy;
      nt.x = clusters[ci].cx;
      nt.y = clusters[ci].cy;
      nt.z = clusters[ci].cz;
      nt.radius = clusters[ci].radius;
      nt.size_z = std::max(0.20, clusters[ci].size_z);
      nt.hits = 1;
      nt.last_seen_sec = stamp_sec;
      nt.is_moving = false;
      tracks_.push_back(nt);
    }
  }

  const std::vector<ObstacleTrack>& tracks() const { return tracks_; }

 private:
  TrackerConfig cfg_;
  std::vector<ObstacleTrack> tracks_;
  int next_id_{1};
};

}  // namespace go2edu_sensor_adapter
