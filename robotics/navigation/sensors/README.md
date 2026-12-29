# navigation/sensors

Per-sensor processing feeding the localization stack.

## Modules

| Module | Contents |
| --- | --- |
| `lidar_processing.py` | range clipping, median outlier rejection, polar->cartesian, gap-based scan segmentation, nearest obstacle |
| `imu_processing.py` | stationary gyro-bias calibration, complementary roll/pitch filter, heading integration |
| `gps_processing.py` | haversine distance, small-angle ENU projection (+ inverse), jump-rejecting smoothing filter |
| `sensor_fusion.py` | complementary heading fusion, scalar position Kalman, full `SensorFusion` pose estimator |

## Data flow

```
lidar  -> lidar_processing -> GridMapper / MCL
imu    -> imu_processing   -> SensorFusion.update_heading
gps    -> gps_processing   -> SensorFusion.update_position
wheels -> odometry         -> SensorFusion.predict
```
