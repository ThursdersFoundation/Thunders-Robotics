# thunders_sensors

Sensor nodes for the Thunders Robotic platform (Python, ament_python).

## Nodes

| Node | Input | Output | Notes |
| --- | --- | --- | --- |
| `imu_node` | `/hardware/imu_raw` (firmware MPU6050 telemetry) | `/imu/data` | Adds covariances, applies gyro-bias correction. Service `/imu/calibrate` starts a 200-sample bias calibration (robot must be still). |
| `lidar_node` | `/hardware/scan_sectors` (16-sector RPLidar A1M8 summary) | `/scan` | Clamps ranges into the 0.15–12 m sensor envelope; out-of-range sectors become `inf` so the costmap treats them as unknown. |
| `camera_node` | USB camera via OpenCV | `/image_raw`, `/camera_info` | Direct numpy→`sensor_msgs/Image` packing, no cv_bridge. Pinhole intrinsics in `config/sensors.yaml`. |
| `gps_node` | NMEA 0183 over serial | `/gps/fix`, `/gps/status` | Built-in GGA parser (no pynmea2). HDOP-based diagonal covariance. Optional for indoor use. |
| `sensor_fusion_node` | `/odom` + `/imu/data` | `/odom_fused` | Lightweight 2D EKF (`ekf_core.py`, pure math): wheel-odometry prediction, IMU yaw update. Dependency-free fallback for robot_localization (`thunders_bringup/config/ekf.yaml`). |

## Quick start

```bash
ros2 launch thunders_sensors sensors.launch.py                # camera on, GPS off
ros2 launch thunders_sensors sensors.launch.py with_gps:=true
ros2 service call /imu/calibrate std_srvs/srv/Trigger
```

## Tests

`test/test_sensor_fusion.py` covers the EKF (straight-line prediction, yaw
convergence, covariance shrinkage, reset) and the NMEA GGA parser. All tests
run on a plain host without ROS installed:

```bash
python3 -m unittest discover -s test -v
```
