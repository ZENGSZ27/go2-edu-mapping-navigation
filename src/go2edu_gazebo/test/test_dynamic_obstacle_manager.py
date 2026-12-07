import math
import os
import sys
import yaml

from builtin_interfaces.msg import Time

SCRIPTS_DIR = os.path.normpath(
    os.path.join(os.path.dirname(__file__), '..', 'scripts')
)
CONFIG_DIR = os.path.normpath(
    os.path.join(os.path.dirname(__file__), '..', 'config')
)
if SCRIPTS_DIR not in sys.path:
    sys.path.insert(0, SCRIPTS_DIR)

import dynamic_obstacle_manager as dom  # noqa: E402


def test_load_dynamic_obstacles_yaml():
    cfg = dom.load_obstacle_specs(os.path.join(CONFIG_DIR, 'dynamic_obstacles.yaml'))
    names = [obs['name'] for obs in cfg['obstacles']]
    assert names == [
        'dyn_obs_lateral',
        'dyn_obs_longitudinal',
        'dyn_obs_crossing_1',
        'dyn_obs_crossing_2',
    ]


def test_compute_obstacle_pose_periodicity():
    cfg = dom.load_obstacle_specs(os.path.join(CONFIG_DIR, 'dynamic_obstacles.yaml'))
    lat = cfg['obstacles'][0]
    p0 = dom.compute_obstacle_pose(lat, 0.0)
    pT = dom.compute_obstacle_pose(lat, float(lat['period']))
    assert math.isclose(p0[0], 2.5, abs_tol=1e-6)
    assert math.isclose(p0[1], 0.0, abs_tol=1e-6)
    assert math.isclose(p0[0], pT[0], abs_tol=1e-6)
    assert math.isclose(p0[1], pT[1], abs_tol=1e-6)
    # Quarter period should reach positive Y amplitude
    pQ = dom.compute_obstacle_pose(lat, float(lat['period']) / 4.0)
    assert math.isclose(pQ[1], 2.0, abs_tol=1e-6)


def test_build_pose_array_count_and_frame():
    cfg = dom.load_obstacle_specs(os.path.join(CONFIG_DIR, 'dynamic_obstacles.yaml'))
    stamp = Time(sec=1, nanosec=500000000)
    arr = dom.build_pose_array(cfg['obstacles'], 1.5, stamp, frame_id='world')
    assert arr.header.frame_id == 'world'
    assert len(arr.poses) == 4
    # Longitudinal obstacle moves in X, fixed in Y=-1.8
    assert math.isclose(arr.poses[1].position.y, -1.8, abs_tol=1e-6)


def test_world_bounds_yaml_covers_all_five_worlds():
    with open(os.path.join(CONFIG_DIR, 'world_bounds.yaml'), 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    worlds = data['worlds']
    expected = {
        'world_01_empty_room.world',
        'world_02_indoor_corridor.world',
        'world_03_static_obstacles.world',
        'world_04_narrow_passage.world',
        'world_05_dynamic_obstacles.world',
    }
    assert set(worlds.keys()) == expected
    for wname, wcfg in worlds.items():
        assert len(wcfg['static_obstacles']) >= 4, f'{wname} missing static obstacles'
