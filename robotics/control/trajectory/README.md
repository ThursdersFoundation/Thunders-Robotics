# control/trajectory

Trajectory generation, profiles and tracking.

## Modules

- `polynomial_trajectory.py` - cubic / quintic coefficient solvers with
  arbitrary boundary conditions, `min_jerk` interpolation, `PolynomialTrajectory`
  sampler returning (pos, vel, acc).
- `velocity_profile.py` - `TrapezoidalProfile` with automatic triangular
  fallback when the displacement is too short to reach `v_max`.
- `trajectory_generator.py` - `TrajectoryGenerator`: waypoint list ->
  per-segment durations (from the profile) + per-axis quintics;
  `MultiAxisTrajectory` frames helper.
- `trajectory_tracking.py` - `TrajectoryTrackingController`: PD feedback +
  velocity/acceleration feed-forward with saturation.
