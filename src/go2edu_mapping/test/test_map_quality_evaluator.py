import importlib.util
import math
import os
import sys

import numpy as np
import yaml


def _load_evaluator():
    script_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'scripts', 'map_quality_evaluator.py')
    )
    spec = importlib.util.spec_from_file_location('map_quality_evaluator', script_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_synthetic_map(tmp_dir, world_bounds_path, world_name='world_01_empty_room.world', add_noise=False):
    mod = _load_evaluator()
    _, world_cfg = mod.resolve_world_entry(world_bounds_path, world_name)
    res = 0.05
    ox, oy = -7.0, -6.0
    width, height = 280, 240  # 14m x 12m
    # 254 = free, 0 = occupied, 205 = unknown
    img = np.full((height, width), 254, dtype=np.uint8)

    # Rasterize expected static obstacle surfaces onto PGM
    for obs in world_cfg['static_obstacles']:
        for wx, wy in mod._sample_obstacle_boundary(obs, 0.03):
            col = int(math.floor((wx - ox) / res))
            row = height - 1 - int(math.floor((wy - oy) / res))
            if 0 <= row < height and 0 <= col < width:
                img[row, col] = 0

    if add_noise:
        # Place 2 isolated single-pixel noise islands far from walls
        img[120, 140] = 0
        img[100, 120] = 0

    pgm_path = os.path.join(str(tmp_dir), 'test_map.pgm')
    with open(pgm_path, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        f.write(img.tobytes())

    yaml_path = os.path.join(str(tmp_dir), 'test_map.yaml')
    with open(yaml_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump({
            'image': 'test_map.pgm',
            'resolution': res,
            'origin': [ox, oy, 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.196,
        }, f)
    return mod, yaml_path


def test_map_quality_perfect_synthetic(tmp_path):
    world_bounds = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..', 'go2edu_gazebo', 'config', 'world_bounds.yaml')
    )
    mod, yaml_path = _write_synthetic_map(tmp_path, world_bounds, add_noise=False)
    report = mod.evaluate_map(yaml_path, world_bounds, 'world_01_empty_room')

    assert report['pass'] is True
    assert report['completeness']['wall_coverage_ratio'] >= 0.95
    assert report['completeness']['free_space_coverage_ratio'] >= 0.95
    assert report['wall_continuity']['wall_continuity_score'] >= 0.95
    assert report['noise_islands']['noise_island_count'] == 0
    assert report['distortion']['mean_wall_error_m'] <= 0.05


def test_map_quality_detects_noise_islands(tmp_path):
    world_bounds = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', '..', 'go2edu_gazebo', 'config', 'world_bounds.yaml')
    )
    mod, yaml_path = _write_synthetic_map(tmp_path, world_bounds, add_noise=True)
    report = mod.evaluate_map(yaml_path, world_bounds, 'world_01_empty_room.world')

    assert report['noise_islands']['noise_island_count'] == 2
    assert report['noise_islands']['noise_pixel_count'] == 2
