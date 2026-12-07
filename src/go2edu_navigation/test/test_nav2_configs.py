import os
import xml.etree.ElementTree as ET

import yaml


PKG_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
EXPECTED_FOOTPRINT = '[[0.36, 0.20], [0.36, -0.20], [-0.36, -0.20], [-0.36, 0.20]]'


def _load_yaml(rel_path):
    with open(os.path.join(PKG_DIR, rel_path), 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_costmaps_and_velocity_chain_wiring():
    for fname in ('config/nav2_mppi_omni.yaml', 'config/nav2_mppi_diff.yaml', 'config/nav2_rpp.yaml'):
        cfg = _load_yaml(fname)
        for scope in ('local_costmap', 'global_costmap'):
            params = cfg[scope][scope]['ros__parameters']
            assert params['use_sim_time'] is True
            assert params['robot_base_frame'] == 'base_footprint'
            assert params['footprint'] == EXPECTED_FOOTPRINT
            assert params['resolution'] == 0.05
            assert params['inflation_layer']['inflation_radius'] == 0.40
            assert params['inflation_layer']['cost_scaling_factor'] == 5.5
            assert params['obstacle_layer']['scan']['topic'] == '/scan'
            assert params['obstacle_layer']['scan']['data_type'] == 'LaserScan'

        local_p = cfg['local_costmap']['local_costmap']['ros__parameters']
        assert local_p['rolling_window'] is True
        assert local_p['width'] == 6 and local_p['height'] == 6

        cm_p = cfg['collision_monitor']['ros__parameters']
        assert cm_p['cmd_vel_in_topic'] == 'cmd_vel_smoothed'
        assert cm_p['cmd_vel_out_topic'] == 'cmd_vel_monitored'
        assert cm_p['observation_sources'] == ['scan']
        assert cm_p['scan']['topic'] == '/scan'
        assert len(cm_p['PolygonStop']['points']) == 8
        assert len(cm_p['PolygonSlow']['points']) == 8
        assert cfg['bt_navigator']['ros__parameters']['robot_base_frame'] == 'base_footprint'
        assert cfg['bt_navigator_navigate_to_pose_rclcpp_node']['ros__parameters']['robot_base_frame'] == 'base_footprint'
        assert cfg['bt_navigator_navigate_through_poses_rclcpp_node']['ros__parameters']['robot_base_frame'] == 'base_footprint'


def test_mppi_bounds_and_modes():
    omni = _load_yaml('config/nav2_mppi_omni.yaml')['controller_server']['ros__parameters']
    assert omni['controller_frequency'] == 12.5
    fp_omni = omni['FollowPath']
    assert fp_omni['motion_model'] == 'Omni'
    assert fp_omni['vx_max'] == 0.40
    assert fp_omni['vx_min'] == -0.20
    assert fp_omni['vy_max'] == 0.18
    assert fp_omni['wz_max'] == 0.70
    assert fp_omni['batch_size'] == 800
    assert fp_omni['time_steps'] == 30
    assert fp_omni['model_dt'] == 0.08
    assert fp_omni['model_dt'] >= (1.0 / omni['controller_frequency']) - 1e-9

    diff = _load_yaml('config/nav2_mppi_diff.yaml')['controller_server']['ros__parameters']
    assert diff['controller_frequency'] == 12.5
    fp_diff = diff['FollowPath']
    assert fp_diff['motion_model'] == 'DiffDrive'
    assert fp_diff['vy_max'] == 0.0
    assert fp_diff['vx_max'] == 0.40
    assert fp_diff['wz_max'] == 0.70
    assert fp_diff['model_dt'] >= (1.0 / diff['controller_frequency']) - 1e-9


def test_planner_overrides():
    navfn = _load_yaml('config/nav2_navfn_override.yaml')['planner_server']['ros__parameters']
    smac = _load_yaml('config/nav2_smac2d_override.yaml')['planner_server']['ros__parameters']
    assert navfn['GridBased']['plugin'] == 'nav2_navfn_planner/NavfnPlanner'
    assert smac['GridBased']['plugin'] == 'nav2_smac_planner/SmacPlanner2D'


def test_behavior_trees_xml_valid():
    bt1 = ET.parse(os.path.join(PKG_DIR, 'behavior_trees', 'continuous_nav_bt.xml')).getroot()
    rc = bt1.find('.//RateController')
    assert rc is not None
    hz = float(rc.attrib['hz'])
    assert 0.5 <= hz <= 1.0
    assert bt1.find('.//ComputePathToPose') is not None
    assert bt1.find('.//FollowPath') is not None

    bt2 = ET.parse(os.path.join(PKG_DIR, 'behavior_trees', 'continuous_nav_through_poses_bt.xml')).getroot()
    rc2 = bt2.find('.//RateController')
    assert rc2 is not None
    assert 0.5 <= float(rc2.attrib['hz']) <= 1.0
    rpg = bt2.find('.//RemovePassedGoals')
    assert rpg is not None
    assert rpg.attrib.get('robot_base_frame') == 'base_footprint'
    assert bt2.find('.//ComputePathThroughPoses') is not None


def test_dynamic_obstacle_bridge_prediction():
    import importlib.util
    bridge_path = os.path.join(PKG_DIR, 'scripts', 'dynamic_obstacle_costmap_bridge.py')
    spec = importlib.util.spec_from_file_location('dynamic_obstacle_costmap_bridge', bridge_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    pts = mod.generate_predicted_points(
        obstacles=[
            {'id': 1, 'x': 2.0, 'y': 0.0, 'vx': 0.0, 'vy': -0.5, 'speed': 0.5, 'radius': 0.25, 'is_moving': True},
            {'id': 2, 'x': 1.0, 'y': 1.0, 'vx': 0.0, 'vy': 0.0, 'speed': 0.0, 'radius': 0.25, 'is_moving': False},
        ],
        robot_pose_xyyaw=(0.0, 0.0, 0.0),
    )
    # 180 clearing ring points at 4.2m + predicted obstacle ring points inside 3.2m
    clearing_pts = [(x, y, z) for x, y, z in pts if (x ** 2 + y ** 2) ** 0.5 > 3.5]
    marked_pts = [(x, y, z) for x, y, z in pts if (x ** 2 + y ** 2) ** 0.5 <= 3.5]
    assert len(clearing_pts) == 180
    assert len(marked_pts) > 0
    assert all(((x ** 2 + y ** 2) ** 0.5) >= 0.65 for x, y, _ in marked_pts)

    for fname in ('config/nav2_mppi_omni.yaml', 'config/nav2_mppi_diff.yaml', 'config/nav2_rpp.yaml'):
        cfg = _load_yaml(fname)
        g_obs = cfg['global_costmap']['global_costmap']['ros__parameters']['obstacle_layer']
        assert g_obs['observation_sources'] == 'scan'
        l_pred = cfg['local_costmap']['local_costmap']['ros__parameters']['predicted_obstacle_layer']
        assert l_pred['predicted_cloud']['clearing'] is True
