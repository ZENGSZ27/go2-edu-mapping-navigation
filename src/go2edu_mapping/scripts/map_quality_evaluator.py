#!/usr/bin/env python3
"""Evaluate saved 2D occupancy grid maps (.yaml + .pgm) against world_bounds.yaml.

Computes quantitative metrics for:
  1. Map completeness (free-space coverage & expected wall/obstacle coverage)
  2. Wall continuity (gap analysis along expected static obstacle boundaries)
  3. Noise islands (connected-component analysis of isolated spurious occupied pixels)
  4. Loop-closure / geometric distortion (wall registration error & bounding aspect error)
"""

from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
import sys
from typing import Any, Dict, List, Tuple

import numpy as np
import yaml


def load_pgm(pgm_path: str) -> np.ndarray:
    """Load an ASCII (P2) or binary (P5) PGM grayscale image as a 2D uint8/uint16 array."""
    with open(pgm_path, 'rb') as f:
        data = f.read()

    idx = 0
    n = len(data)

    def _next_token() -> bytes:
        nonlocal idx
        while idx < n:
            if data[idx:idx + 1] == b'#':
                nl = data.find(b'\n', idx)
                idx = n if nl == -1 else nl + 1
            elif data[idx:idx + 1].isspace():
                idx += 1
            else:
                break
        start = idx
        while idx < n and not data[idx:idx + 1].isspace() and data[idx:idx + 1] != b'#':
            idx += 1
        return data[start:idx]

    magic = _next_token()
    if magic not in (b'P5', b'P2'):
        raise ValueError(f"Unsupported PGM format {magic!r} in '{pgm_path}' (expected P5 or P2)")

    width = int(_next_token())
    height = int(_next_token())
    maxval = int(_next_token())

    if magic == b'P5':
        # Exactly one whitespace character separates header maxval from binary pixel raster.
        if idx < n and data[idx:idx + 1].isspace():
            idx += 1
        dtype = np.uint8 if maxval < 256 else np.dtype('>u2')
        expected_bytes = width * height * (1 if maxval < 256 else 2)
        raster = data[idx:idx + expected_bytes]
        if len(raster) < expected_bytes:
            raise ValueError(
                f"Truncated PGM raster in '{pgm_path}': got {len(raster)} bytes, expected {expected_bytes}"
            )
        img = np.frombuffer(raster, dtype=dtype).reshape((height, width)).astype(np.float64)
    else:
        vals = [int(_next_token()) for _ in range(width * height)]
        img = np.array(vals, dtype=np.float64).reshape((height, width))

    return img, float(maxval)


def load_map(map_yaml_path: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Dict[str, Any]]:
    """Load map YAML + PGM and classify cells into occupied, free, and unknown masks.

    Returns (occupied_mask, free_mask, unknown_mask, metadata) where row 0 corresponds
    to the top of the image (highest Y) and world coordinates follow ROS map_server convention:
      x = origin_x + (col + 0.5) * resolution
      y = origin_y + (height - 1 - row + 0.5) * resolution
    """
    with open(map_yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)

    image_rel = meta['image']
    image_path = (
        image_rel
        if os.path.isabs(image_rel)
        else os.path.join(os.path.dirname(os.path.abspath(map_yaml_path)), image_rel)
    )
    img, maxval = load_pgm(image_path)

    resolution = float(meta['resolution'])
    origin = [float(v) for v in meta['origin']]
    negate = int(meta.get('negate', 0))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))

    # ROS map_server trinary occupancy probability conversion
    if negate:
        occ_prob = img / maxval
    else:
        occ_prob = (maxval - img) / maxval

    occupied = occ_prob > occupied_thresh
    free = occ_prob < free_thresh
    unknown = ~(occupied | free)

    meta_out = {
        'resolution': resolution,
        'origin': origin,
        'width': int(img.shape[1]),
        'height': int(img.shape[0]),
        'occupied_thresh': occupied_thresh,
        'free_thresh': free_thresh,
        'negate': negate,
        'image_path': image_path,
    }
    return occupied, free, unknown, meta_out


def resolve_world_entry(world_bounds_path: str, world_name: str) -> Tuple[str, Dict[str, Any]]:
    with open(world_bounds_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    worlds = data.get('worlds', {})
    candidates = [world_name, os.path.basename(world_name)]
    if not world_name.endswith('.world'):
        candidates.append(f'{world_name}.world')
    for cand in candidates:
        if cand in worlds:
            return cand, worlds[cand]
    raise KeyError(f"World '{world_name}' not found in '{world_bounds_path}'. Available: {list(worlds.keys())}")


def _sample_obstacle_boundary(obs: Dict[str, Any], step: float) -> List[Tuple[float, float]]:
    """Sample world-frame (x, y) boundary points along a static box or cylinder."""
    pts: List[Tuple[float, float]] = []
    otype = obs.get('type', 'box')
    cx = float(obs['cx'])
    cy = float(obs['cy'])
    if otype == 'cylinder':
        r = float(obs['radius'])
        circumference = max(2.0 * math.pi * r, step)
        n = max(12, int(math.ceil(circumference / step)))
        for i in range(n):
            theta = 2.0 * math.pi * i / n
            pts.append((cx + r * math.cos(theta), cy + r * math.sin(theta)))
    else:
        sx = float(obs['sx'])
        sy = float(obs['sy'])
        yaw = float(obs.get('yaw', 0.0))
        cyaw = math.cos(yaw)
        syaw = math.sin(yaw)
        hx = sx * 0.5
        hy = sy * 0.5
        nx = max(2, int(math.ceil(sx / step)))
        ny = max(2, int(math.ceil(sy / step)))
        local_pts: List[Tuple[float, float]] = []
        for i in range(nx):
            x = -hx + sx * (i / max(1, nx - 1))
            local_pts.append((x, hy))
            local_pts.append((x, -hy))
        for j in range(1, ny - 1):
            y = -hy + sy * (j / max(1, ny - 1))
            local_pts.append((-hx, y))
            local_pts.append((hx, y))
        for lx, ly in local_pts:
            wx = cx + lx * cyaw - ly * syaw
            wy = cy + lx * syaw + ly * cyaw
            pts.append((wx, wy))
    return pts


def _point_in_obstacle(x: float, y: float, obs: Dict[str, Any], margin: float = 0.0) -> bool:
    cx = float(obs['cx'])
    cy = float(obs['cy'])
    if obs.get('type', 'box') == 'cylinder':
        r = float(obs['radius']) + margin
        return (x - cx) ** 2 + (y - cy) ** 2 <= r * r
    yaw = float(obs.get('yaw', 0.0))
    dx = x - cx
    dy = y - cy
    cyaw = math.cos(-yaw)
    syaw = math.sin(-yaw)
    lx = dx * cyaw - dy * syaw
    ly = dx * syaw + dy * cyaw
    return abs(lx) <= float(obs['sx']) * 0.5 + margin and abs(ly) <= float(obs['sy']) * 0.5 + margin


def _distance_to_obstacle_surface(x: float, y: float, obs: Dict[str, Any]) -> float:
    """Unsigned Euclidean distance from (x, y) to the obstacle boundary."""
    cx = float(obs['cx'])
    cy = float(obs['cy'])
    if obs.get('type', 'box') == 'cylinder':
        r = float(obs['radius'])
        return abs(math.hypot(x - cx, y - cy) - r)
    yaw = float(obs.get('yaw', 0.0))
    dx = x - cx
    dy = y - cy
    cyaw = math.cos(-yaw)
    syaw = math.sin(-yaw)
    lx = dx * cyaw - dy * syaw
    ly = dx * syaw + dy * cyaw
    hx = float(obs['sx']) * 0.5
    hy = float(obs['sy']) * 0.5
    qx = abs(lx) - hx
    qy = abs(ly) - hy
    if qx > 0.0 or qy > 0.0:
        return math.hypot(max(qx, 0.0), max(qy, 0.0))
    return -max(qx, qy)


def _connected_components_8(mask: np.ndarray) -> List[int]:
    """Return pixel counts of all 8-connected components in boolean mask."""
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    sizes: List[int] = []
    ys, xs = np.nonzero(mask)
    for sy, sx in zip(ys.tolist(), xs.tolist()):
        if visited[sy, sx]:
            continue
        q = deque([(sy, sx)])
        visited[sy, sx] = True
        count = 0
        while q:
            cy, cx = q.popleft()
            count += 1
            for dy in (-1, 0, 1):
                ny = cy + dy
                if ny < 0 or ny >= h:
                    continue
                for dx in (-1, 0, 1):
                    if dy == 0 and dx == 0:
                        continue
                    nx = cx + dx
                    if 0 <= nx < w and mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        q.append((ny, nx))
        sizes.append(count)
    return sizes


def evaluate_map(
    map_yaml_path: str,
    world_bounds_path: str,
    world_name: str,
    wall_match_tol_m: float = 0.25,
    noise_max_island_cells: int = 4,
    min_wall_coverage: float = 0.70,
    max_mean_wall_error_m: float = 0.15,
    max_noise_pixel_ratio: float = 0.05,
) -> Dict[str, Any]:
    """Compute map completeness, wall continuity, noise islands, and distortion metrics."""
    occupied, free, unknown, meta = load_map(map_yaml_path)
    resolved_world, world_cfg = resolve_world_entry(world_bounds_path, world_name)

    res = meta['resolution']
    ox, oy = meta['origin'][0], meta['origin'][1]
    h, w = meta['height'], meta['width']

    bounds = world_cfg['bounds']
    xmin, xmax = float(bounds['xmin']), float(bounds['xmax'])
    ymin, ymax = float(bounds['ymin']), float(bounds['ymax'])
    obstacles = world_cfg.get('static_obstacles', [])

    # Convert occupied pixels to world coordinates
    occ_rows, occ_cols = np.nonzero(occupied)
    occ_wx = ox + (occ_cols.astype(np.float64) + 0.5) * res
    occ_wy = oy + ((h - 1 - occ_rows).astype(np.float64) + 0.5) * res
    occ_pts = np.column_stack([occ_wx, occ_wy]) if len(occ_rows) > 0 else np.zeros((0, 2))

    # 1. Free-space completeness inside world bounds (excluding interior static obstacles)
    grid_x = ox + (np.arange(w, dtype=np.float64) + 0.5) * res
    grid_y = oy + ((h - 1 - np.arange(h, dtype=np.float64)) + 0.5) * res
    gx, gy = np.meshgrid(grid_x, grid_y)
    in_bounds = (gx >= xmin) & (gx <= xmax) & (gy >= ymin) & (gy <= ymax)

    # Approximate expected interior free cells by sampling inside room bounds
    interior_step = max(res, 0.10)
    sx_vals = np.arange(xmin + interior_step * 0.5, xmax, interior_step)
    sy_vals = np.arange(ymin + interior_step * 0.5, ymax, interior_step)
    expected_free_count = 0
    covered_free_count = 0
    for wx in sx_vals:
        for wy in sy_vals:
            if any(_point_in_obstacle(float(wx), float(wy), obs, margin=0.05) for obs in obstacles):
                continue
            expected_free_count += 1
            col = int(math.floor((wx - ox) / res))
            row = h - 1 - int(math.floor((wy - oy) / res))
            if 0 <= row < h and 0 <= col < w and free[row, col]:
                covered_free_count += 1

    free_space_coverage_ratio = (
        float(covered_free_count) / float(expected_free_count)
        if expected_free_count > 0
        else 0.0
    )
    explored_area_m2 = float(np.sum((free | occupied) & in_bounds)) * (res * res)
    expected_interior_area_m2 = float(expected_free_count) * (interior_step * interior_step)

    # 2. Wall / static obstacle boundary coverage & continuity
    sample_step = max(res, 0.08)
    total_boundary_pts = 0
    hit_boundary_pts = 0
    max_wall_gap_m = 0.0
    per_obstacle_coverage: Dict[str, float] = {}

    for obs in obstacles:
        bpts = _sample_obstacle_boundary(obs, sample_step)
        if not bpts:
            continue
        obs_hits = 0
        cur_gap = 0
        obs_max_gap = 0
        for bx, by in bpts:
            # Skip points completely outside room bounds (outer wall thickness back-faces)
            if bx < xmin - 0.15 or bx > xmax + 0.15 or by < ymin - 0.15 or by > ymax + 0.15:
                continue
            total_boundary_pts += 1
            hit = False
            if len(occ_pts) > 0:
                dists_sq = (occ_pts[:, 0] - bx) ** 2 + (occ_pts[:, 1] - by) ** 2
                if float(np.min(dists_sq)) <= wall_match_tol_m ** 2:
                    hit = True
            if hit:
                hit_boundary_pts += 1
                obs_hits += 1
                cur_gap = 0
            else:
                cur_gap += 1
                obs_max_gap = max(obs_max_gap, cur_gap)
        valid_pts = sum(
            1
            for bx, by in bpts
            if not (bx < xmin - 0.15 or bx > xmax + 0.15 or by < ymin - 0.15 or by > ymax + 0.15)
        )
        if valid_pts > 0:
            per_obstacle_coverage[obs['name']] = round(obs_hits / float(valid_pts), 4)
            max_wall_gap_m = max(max_wall_gap_m, obs_max_gap * sample_step)

    wall_coverage_ratio = (
        float(hit_boundary_pts) / float(total_boundary_pts)
        if total_boundary_pts > 0
        else 0.0
    )
    wall_continuity_score = max(0.0, min(1.0, 1.0 - (max_wall_gap_m / max(xmax - xmin, 1.0))))

    # 3. Noise islands (small occupied components far from any expected obstacle)
    # Build mask of occupied cells that are NOT near any expected static obstacle
    spurious_mask = np.zeros_like(occupied, dtype=bool)
    wall_errors: List[float] = []
    for r_idx, c_idx, wx, wy in zip(occ_rows.tolist(), occ_cols.tolist(), occ_wx.tolist(), occ_wy.tolist()):
        if not obstacles:
            spurious_mask[r_idx, c_idx] = True
            continue
        min_d = min(_distance_to_obstacle_surface(wx, wy, obs) for obs in obstacles)
        if min_d <= wall_match_tol_m * 1.5:
            wall_errors.append(min_d)
        else:
            spurious_mask[r_idx, c_idx] = True

    all_occ_components = _connected_components_8(occupied)
    spurious_components = _connected_components_8(spurious_mask)
    noise_islands = [sz for sz in spurious_components if sz <= noise_max_island_cells]
    total_occ_pixels = int(np.sum(occupied))
    noise_pixel_ratio = (
        float(sum(noise_islands)) / float(total_occ_pixels)
        if total_occ_pixels > 0
        else 0.0
    )

    # 4. Loop-closure / geometric distortion metrics
    if wall_errors:
        arr_err = np.array(wall_errors, dtype=np.float64)
        mean_wall_error_m = float(np.mean(arr_err))
        rmse_wall_error_m = float(np.sqrt(np.mean(arr_err ** 2)))
        p95_wall_error_m = float(np.percentile(arr_err, 95))
        max_wall_error_m = float(np.max(arr_err))
    else:
        mean_wall_error_m = float('inf')
        rmse_wall_error_m = float('inf')
        p95_wall_error_m = float('inf')
        max_wall_error_m = float('inf')

    # Room bounding span distortion from occupied pixels within expanded bounds
    in_room_occ = (
        (occ_wx >= xmin - 0.5) & (occ_wx <= xmax + 0.5) &
        (occ_wy >= ymin - 0.5) & (occ_wy <= ymax + 0.5)
    )
    if np.any(in_room_occ):
        obs_span_x = float(np.max(occ_wx[in_room_occ]) - np.min(occ_wx[in_room_occ]))
        obs_span_y = float(np.max(occ_wy[in_room_occ]) - np.min(occ_wy[in_room_occ]))
    else:
        obs_span_x = 0.0
        obs_span_y = 0.0
    exp_span_x = xmax - xmin
    exp_span_y = ymax - ymin
    dx_err_m = abs(obs_span_x - exp_span_x)
    dy_err_m = abs(obs_span_y - exp_span_y)
    scale_distortion_pct = 100.0 * max(
        dx_err_m / max(exp_span_x, 1e-6),
        dy_err_m / max(exp_span_y, 1e-6),
    )

    passed = (
        wall_coverage_ratio >= min_wall_coverage
        and mean_wall_error_m <= max_mean_wall_error_m
        and noise_pixel_ratio <= max_noise_pixel_ratio
    )

    return {
        'world': resolved_world,
        'map_yaml': os.path.abspath(map_yaml_path),
        'resolution_m': res,
        'dimensions_px': [w, h],
        'total_occupied_pixels': total_occ_pixels,
        'total_free_pixels': int(np.sum(free)),
        'completeness': {
            'explored_area_m2': round(explored_area_m2, 3),
            'expected_interior_area_m2': round(expected_interior_area_m2, 3),
            'free_space_coverage_ratio': round(free_space_coverage_ratio, 4),
            'wall_coverage_ratio': round(wall_coverage_ratio, 4),
            'per_obstacle_coverage': per_obstacle_coverage,
        },
        'wall_continuity': {
            'max_wall_gap_m': round(max_wall_gap_m, 3),
            'wall_continuity_score': round(wall_continuity_score, 4),
        },
        'noise_islands': {
            'total_occupied_components': len(all_occ_components),
            'spurious_components': len(spurious_components),
            'noise_island_count': len(noise_islands),
            'noise_pixel_count': int(sum(noise_islands)),
            'noise_pixel_ratio': round(noise_pixel_ratio, 5),
        },
        'distortion': {
            'matched_wall_pixels': len(wall_errors),
            'mean_wall_error_m': round(mean_wall_error_m, 4) if math.isfinite(mean_wall_error_m) else None,
            'rmse_wall_error_m': round(rmse_wall_error_m, 4) if math.isfinite(rmse_wall_error_m) else None,
            'p95_wall_error_m': round(p95_wall_error_m, 4) if math.isfinite(p95_wall_error_m) else None,
            'max_wall_error_m': round(max_wall_error_m, 4) if math.isfinite(max_wall_error_m) else None,
            'observed_span_m': [round(obs_span_x, 3), round(obs_span_y, 3)],
            'expected_span_m': [round(exp_span_x, 3), round(exp_span_y, 3)],
            'span_error_m': [round(dx_err_m, 3), round(dy_err_m, 3)],
            'scale_distortion_pct': round(scale_distortion_pct, 2),
        },
        'thresholds': {
            'min_wall_coverage': min_wall_coverage,
            'max_mean_wall_error_m': max_mean_wall_error_m,
            'max_noise_pixel_ratio': max_noise_pixel_ratio,
        },
        'pass': passed,
    }


def _default_world_bounds_path() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('go2edu_gazebo'), 'config', 'world_bounds.yaml')
    except Exception:
        return os.path.abspath(
            os.path.join(os.path.dirname(__file__), '..', '..', 'go2edu_gazebo', 'config', 'world_bounds.yaml')
        )


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Evaluate saved SLAM map quality against world_bounds.yaml')
    parser.add_argument('--map', required=True, help='Path to saved map .yaml file')
    parser.add_argument('--world', required=True, help='World name in world_bounds.yaml (e.g. world_01_empty_room)')
    parser.add_argument('--world-bounds', default=_default_world_bounds_path(), help='Path to world_bounds.yaml')
    parser.add_argument('--wall-tol', type=float, default=0.25, help='Wall matching tolerance in meters')
    parser.add_argument('--min-wall-coverage', type=float, default=0.70, help='Minimum wall coverage ratio')
    parser.add_argument('--max-wall-error', type=float, default=0.15, help='Maximum mean wall error in meters')
    parser.add_argument('--max-noise-ratio', type=float, default=0.05, help='Maximum noise pixel ratio')
    parser.add_argument('--json-out', default='', help='Optional path to write JSON metrics report')
    parser.add_argument('--strict', action='store_true', help='Exit non-zero if quality check fails')
    args = parser.parse_args(argv)

    result = evaluate_map(
        map_yaml_path=args.map,
        world_bounds_path=args.world_bounds,
        world_name=args.world,
        wall_match_tol_m=args.wall_tol,
        min_wall_coverage=args.min_wall_coverage,
        max_mean_wall_error_m=args.max_wall_error,
        max_noise_pixel_ratio=args.max_noise_ratio,
    )

    output = json.dumps(result, indent=2)
    print(output)

    if args.json_out:
        os.makedirs(os.path.dirname(os.path.abspath(args.json_out)), exist_ok=True)
        with open(args.json_out, 'w', encoding='utf-8') as f:
            f.write(output + '\n')

    if args.strict and not result['pass']:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
