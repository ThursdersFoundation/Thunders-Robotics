# 🗺️ Mapping

Builds and maintains occupancy maps from laser scans. Two map layers:

* **`GridMap`** — mutable log-odds working map (evidence accumulates).
* **`OccupancyGrid`** — discrete ROS-style snapshot used by planners.

## Files

| File | Purpose |
|---|---|
| `map_manager.py` | Façade: owns the map, feeds scans, snapshots planning grids, persists |
| `occupancy_grid.py` | ROS-style discrete grid + `bresenham_line` + inflation |
| `grid_map.py` | Log-odds map with clamped evidence updates |
| `point_cloud_map.py` | 3D point accumulation, voxel downsample, grid projection |
| `map_builder.py` | Inverse-range sensor model: ray casting scans into the map |
| `map_updater.py` | Mark/clear regions, polygon marking, merging, evidence decay |
| `map_loader.py` | Load PGM+YAML (ROS map_server) and `.npz` maps |
| `map_saver.py` | Save maps as PGM+YAML or `.npz` |
| `slam.py` | Lightweight grid SLAM: odometry predict + correlative scan match + map update |
| `map_visualizer.py` | ASCII + matplotlib rendering |
| `mapping_config.py` | `MappingConfig` dataclass (+ YAML loader) |

## Quick start

```python
from autonomous.mapping import MapManager, MappingConfig
from autonomous.localization import Pose

mm = MapManager(MappingConfig(resolution=0.10))

# mapping with poses from localization
mm.integrate_scan(Pose(0, 0, 0), ranges, angles)
mm.integrate_scan(Pose(0.5, 0, 0.1), ranges, angles)

# inflated snapshot for the planner
planning_grid = mm.get_planning_grid(inflation_radius=0.25)

# persist
mm.save("maps/arena")           # arena.pgm + arena.yaml
mm.save("maps/arena", npz=True) # lossless arena.npz
```

## SLAM

```python
from autonomous.mapping import GridSLAM, MappingConfig

slam = GridSLAM(MappingConfig(resolution=0.05))
pose = slam.step(ranges, angles, v=0.3, w=0.0, dt=0.1)  # each cycle
planning_grid = slam.get_planning_grid()
```

The scan matcher searches a small window (±0.3 m, ±0.15 rad) around the
odometry prediction and scores scan endpoints against the accumulated
occupancy evidence, with a mild prior penalty for large corrections.

## Conventions

* Row 0 / column 0 is the **bottom-left** cell (row 0 is *min y*).
* `OccupancyGrid` values: `-1` unknown, `0` free, `100` occupied.
* PGM images follow ROS: black = occupied, white = free, gray = unknown,
  with image row 0 at the top of the map.
