# SLAM Mapping & Localization Guide (`go2edu_mapping`)

## 1. PointCloud2 → LaserScan Conditioning

[lidar_processor_node.cpp](src/go2edu_sensor_adapter/src/lidar_processor_node.cpp) transforms `/go2edu/lidar/points` into `base_footprint`, removes robot body self-hits (`|x| < 0.42 m`, `|y| < 0.26 m`), slices height `z ∈ [0.12, 0.90] m`, runs spatial outlier filtering (`r = 0.18 m`, `min_neighbors = 1`), and projects a 360-ray `sensor_msgs/LaserScan` onto `/scan` (`0.15–15.0 m`, 10 Hz).

---

## 2. SLAM Toolbox Mapping

Configuration: [slam_toolbox_mapping.yaml](src/go2edu_mapping/config/slam_toolbox_mapping.yaml)
- Mode: `mapping`, resolution `0.05 m`, `map_update_interval: 1.5 s`, `minimum_travel_distance: 0.25 m`, `minimum_travel_heading: 0.25 rad`, loop closing enabled (`loop_search_maximum_distance: 4.0 m`).

```bash
bash scripts/start_mapping.sh --with-sim --headless --world world_02_indoor_corridor
```

All 5 world maps (`.yaml`, `.pgm`, `.posegraph`, `.data`) are stored in `maps/`.

### Verified Map Quality (`map_quality_evaluator.py --strict`, Stage 4)

| World | Wall Coverage | Free Coverage | Mean Error (m) | Scale Distortion | Noise Islands | Result |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `world_01_empty_room` | `0.9466` | `0.9982` | `0.0430` | `1.5%` | `0.0` | PASS |
| `world_02_indoor_corridor` | `0.9890` | `0.9914` | `0.0290` | `0.83%` | `0.0` | PASS |
| `world_03_static_obstacles` | `0.9946` | `0.9961` | `0.0400` | `1.0%` | `0.00214` | PASS |
| `world_04_narrow_passage` | `0.9949` | `0.9959` | `0.0386` | `1.5%` | `0.0` | PASS |
| `world_05_dynamic_obstacles` | `0.8895` | `0.9763` | `0.0363` | `1.0%` | `0.01179` | PASS |

---

## 3. Localization Modes (`amcl` vs `slam_toolbox`)

[localization.launch.py](src/go2edu_mapping/launch/localization.launch.py) enforces a **single** `map -> odom` TF broadcaster:

1. **`localization_mode:=amcl`** *(default)*: launches `nav2_map_server` + `nav2_amcl` (`OmniMotionModel`, `500–2000` particles, `120` beams, `likelihood_field`, `initial_pose: [0, 0, 0]`).
2. **`localization_mode:=slam_toolbox`**: launches `slam_toolbox` in `localization` mode using `.posegraph` (plus optional `map_server` for `/map` only; `slam_toolbox` is the sole `map -> odom` broadcaster).

### Verified Localization Accuracy (`world_03_static_obstacles`, Stage 4 & Stage 9)

| Stage / Test | Mode | Verified `map->odom` Broadcaster | Position RMSE (m) | Max Pos Error (m) | Yaw Err (rad) |
| :--- | :--- | :--- | :---: | :---: | :---: |
| Stage 4 (`#57`) | `amcl` | `['amcl']` | `0.0725` | `0.1469` | `0.0257` (mean) / `0.0714` (max) |
| Stage 4 (`#57`) | `slam_toolbox` | `['slam_toolbox']` | `0.0687` | `0.1506` | `0.0219` (mean) / `0.0566` (max) |
| Stage 9 Nav (`world_03`, `13.87 m`) | `amcl` | `amcl` | `0.0288` | `0.0664` | `0.0271` (RMSE) |
| Stage 9 Nav (`world_03`, `13.62 m`) | `slam_toolbox` | `slam_toolbox` | `0.0238` | `0.0526` | `0.0265` (RMSE) |
