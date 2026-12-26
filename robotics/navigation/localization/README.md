# navigation/localization

State estimation for mobile robots.

## Modules

| Module | Contents |
| --- | --- |
| `odometry.py` | exact-arc `DiffDriveOdometry`, body-twist `OmniDriveOdometry` |
| `particle_filter.py` | generic bootstrap `ParticleFilter` + `systematic_resample`, effective sample size |
| `extended_kalman_filter.py` | generic `ExtendedKalmanFilter` (Joseph-form covariance) + ready-made `PoseEKF` (odom predict, GPS/heading updates) |
| `monte_carlo_localization.py` | `MonteCarloLocalization`: beam-model MCL over the ray-cast occupancy grid |

## Typical stack on Thunders

1. Wheel odometry (`odometry`) runs at high rate for dead reckoning.
2. `PoseEKF` fuses odometry + IMU heading + occasional GPS fixes.
3. Indoors, `MonteCarloLocalization` refines the pose against the map.
