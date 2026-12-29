# navigation/obstacle_avoidance

Local/reactive avoidance for the Thunders mobile bases.

## Modules

- `potential_field.py` - `PotentialField`: attractive quadratic well +
  Stribeck-style repulsive shells, gradient-descent `plan` with local
  minimum detection.
- `velocity_obstacle.py` - `VelocityObstacleNavigator`: samples the velocity
  disc, rejects candidates colliding with *moving* obstacles inside the
  horizon, scores the rest by goal alignment.
- `dynamic_window_approach.py` - `DynamicWindowApproach`: DWA for a
  differential drive - reachable (v, omega) window, constant-command
  rollout, heading + clearance + speed score.

## Choosing a method

| Situation | Method |
| --- | --- |
| Static obstacles, global gradient guidance | `PotentialField` |
| Dynamic obstacles (other robots / people) | `VelocityObstacleNavigator` |
| Kinematic limits matter, local replanning | `DynamicWindowApproach` |
