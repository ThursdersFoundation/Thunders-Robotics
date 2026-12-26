# navigation/mapping

Building maps from sensor data.

## Modules

- `occupancy_grid.py` - `OccupancyGrid`: log-odds storage, world<->cell
  conversions, hit/miss updates, probability and boolean views.
- `grid_mapping.py` - `GridMapper`: Bresenham free-space marking along each
  beam with endpoint hits; `cast_ray` for expected-range queries.
- `slam.py` - `EKFSLAM`: online EKF-SLAM with unicycle motion model,
  Mahalanobis data association, landmark initialisation, Joseph-form update.
- `point_cloud_mapping.py` - `PointCloudMap`: accumulation, grid-accelerated
  outlier removal, count/occupancy grid export.

## Example

```python
from robotics.navigation.mapping import GridMapper, OccupancyGrid

grid = OccupancyGrid(width=80, height=80, resolution=0.05, origin=(-2, -2))
mapper = GridMapper(grid)
mapper.update(pose=(0, 0, 0), ranges=[1.2, 2.0, 0.7],
              angles=[-0.4, 0.0, 0.4], max_range=8.0)
mask = grid.occupancy_array()
```
