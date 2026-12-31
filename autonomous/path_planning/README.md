# 🛣️ Path Planning

Two-layer planning:

* **Global planners** compute a collision-free route start → goal:
  `A*`, `Dijkstra` (grid search) and `RRT`, `RRT*` (sampling-based).
* **The local planner** turns the route into per-cycle velocity
  commands via the dynamic-window approach (DWA).

## Files

| File | Purpose |
|---|---|
| `global_planner.py` | Façade: method dispatch, inflation, smoothing post-process |
| `local_planner.py` | Carrot-on-path + DWA velocity commands at control rate |
| `a_star.py` | 8-connected A* with octile heuristic, no corner cutting |
| `dijkstra.py` | Optimal-cost uniform search (reference / fallback) |
| `rrt.py` | Rapidly-exploring random tree in continuous space |
| `rrt_star.py` | Asymptotically optimal RRT (parent choice + rewiring) |
| `trajectory_generator.py` | Unicycle rollouts, arc sampling, trapezoidal time parameterization |
| `trajectory_optimizer.py` | Elastic-band refinement for clearance + smoothness |
| `path_smoothing.py` | Gradient relaxation, line-of-sight shortcutting, Chaikin |
| `path_validator.py` | Bounds / clearance / unknown / curvature checks |
| `path_visualizer.py` | ASCII + matplotlib rendering |
| `planner_config.py` | Configs + `PathResult` shared container |

## Quick start

```python
from autonomous.mapping import OccupancyGrid
from autonomous.path_planning import GlobalPlanner, GlobalPlannerConfig
from autonomous.localization import Point2D

grid = OccupancyGrid(0.1, 100, 100)          # 10 m x 10 m, all unknown
grid.data[:] = 0                              # mark free
grid.set_world_region(4.5, 0.0, 5.5, 10.0, 100)  # a wall with a gap? see below

planner = GlobalPlanner(GlobalPlannerConfig(method="astar"))
result = planner.plan(Point2D(1, 1), Point2D(8, 8), grid)
if result:
    print(result.planner, result.length, len(result.path))
```

## Choosing a global planner

| Method | Cost | Path quality | Notes |
|---|---|---|---|
| `astar` | low | good, fast | default; heuristic-guided |
| `dijkstra` | medium | optimal | reference implementation |
| `rrt` | low | jagged | big/open spaces, any-angle |
| `rrt_star` | high | near-optimal | best quality, slowest |

## Validation & post-processing

```python
from autonomous.path_planning import PathValidator
v = PathValidator(min_clearance=0.15, max_curvature=1.5)
report = v.validate(result.path, grid)
if not report.valid:
    print(report.reasons)
```
