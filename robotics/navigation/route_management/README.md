# navigation/route_management

Mission-level navigation: visiting points in a good order, then following
them.

## Modules

- `waypoint_manager.py` - `WaypointManager`: active waypoint, tolerance-based
  advancing, loop mode, progress fraction, remaining distance.
- `route_optimizer.py` - `nearest_neighbor_order` seeding + `two_opt` local
  search (`optimize_route` returns before/after lengths).
- `waypoint_follower.py` - `PurePursuit`: lookahead target selection,
  `omega = 2 v sin(alpha) / L` steering, speed ramp near the goal.

## Example

```python
from robotics.navigation.route_management import (WaypointManager,
                                                 optimize_route, PurePursuit)

pts = [(1, 1), (4, 2), (2, 5), (5, 5)]
order, before, after = optimize_route(pts)
manager = WaypointManager([pts[i] for i in order], tolerance=0.2)
follower = PurePursuit([pts[i] for i in order], lookahead=0.5)
cmd = follower.step((0.0, 0.0, 0.0))
```
