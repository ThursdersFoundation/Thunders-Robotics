# navigation/path_planning

Global planners for the Thunders robots.

## Modules

| Module | Contents |
| --- | --- |
| `a_star.py` | A* on occupancy grids, 4/8-connected, octile heuristic, corner-cutting forbidden |
| `dijkstra.py` | uniform-cost search returning `(path, cost)` |
| `rrt.py` | sampling planner for circle-obstacle worlds: goal bias, segment/disc collision checks, tolerance connection |
| `rrt_star.py` | RRT* with neighbour choose-parent + rewiring (asymptotically optimal) |
| `grid_based_planner.py` | `GridPlanner`: world<->grid transforms, binary obstacle inflation, world-coordinate planning facade |

`path_planning.py` (and the package `__init__`) re-export the public API:
`a_star`, `dijkstra`, `rrt_plan`, `rrt_star_plan`, `GridPlanner`.

## Example

```python
import numpy as np
from robotics.navigation.path_planning import GridPlanner

grid = np.zeros((30, 40))
grid[10:12, 5:30] = 1                       # wall
planner = GridPlanner(grid, origin=(0, 0), resolution=0.1, inflate_cells=2)
path = planner.plan((0.5, 0.5), (3.0, 2.5))  # (N, 2) world waypoints
```
