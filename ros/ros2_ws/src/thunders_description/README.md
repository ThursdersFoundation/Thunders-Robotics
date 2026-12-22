# thunders_description

URDF/Xacro model, meshes and visualization configuration of the Thunders
omni-drive robot.

## Model summary (matches the firmware constants)

| Item | Value |
| --- | --- |
| Drive | 4 omni wheels in X configuration (rollers at 45°) |
| Wheel | diameter 80 mm (radius 0.04 m), width 20 mm |
| Wheel positions | (±0.15, ±0.15) m → `L = Lx + Ly = 0.3 m` |
| Chassis | 0.36 × 0.34 × 0.12 m, 3.2 kg |
| IMU | MPU6050, `imu_link` at top center |
| Lidar | RPLidar A1M8, `laser_link` on a printed mount at the front |
| Camera | USB, `camera_link` (+ optical frame) at the front |
| GPS | `gps_link` on a mast |
| Ultrasonic | 4 × HC-SR04 (front / back / left / right) |

## Files

```
urdf/robot.urdf.xacro      top-level xacro (properties + assembly)
urdf/chassis.xacro         base_link macro (mesh, collision, box inertia)
urdf/wheels.xacro          omni wheel macro (continuous joints, 45° rollers)
urdf/sensors.xacro         IMU / lidar / camera / GPS / ultrasonic frames
urdf/robot.urdf            flattened URDF kept in sync (generated)
meshes/                    chassis.stl, wheel.stl, sensor_mount.stl (meters)
rviz/robot_model.rviz      RViz 2 preset (model, TF, /scan, /odom)
config/joint_limits.yaml   16 rad/s wheel limit, VNH5019 effort ceiling
launch/display.launch.py   robot_state_publisher + joint_state_publisher + RViz
```

## Quick start

```bash
ros2 launch thunders_description display.launch.py
# Regenerate the flattened URDF after editing the xacro files:
xacro $(ros2 pkg prefix thunders_description)/share/thunders_description/urdf/robot.urdf.xacro \
  > $(ros2 pkg prefix thunders_description)/share/thunders_description/urdf/robot.urdf
```
