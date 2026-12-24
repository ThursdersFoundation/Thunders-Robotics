# robotics/ — architecture

## Layer diagram

```
                    examples/  (demos tying it all together)
   -----------------------------------------  application layer
   kinematics/          dynamics/          navigation/          control/
   FK / IK / Jacobian   M C G / motors     plan / localise      PID / MPC
   transforms / config  forces / ident     map / avoid          trajectory
                                           routes / sensors     feedback
   -----------------------------------------  domain layer
                    common/  (math, geometry, validation, units, logging)
   -----------------------------------------  foundation layer
                          numpy only
```

## Dependency rules

1. `common` depends on nothing but numpy.
2. Domain packages may import `common` and each other's *stable* leaf
   modules (e.g. dynamics uses kinematics FK; control uses dynamics for
   feed-forward).
3. `examples` and `tests` may import anything.
4. Circular imports are avoided by keeping shared types (`ArmLink`,
   `SerialChain`, `OccupancyGrid`) in leaf modules and importing them
   lazily inside functions when a cycle would form.

## Package map

| Package | Responsibility | Key types |
| --- | --- | --- |
| `kinematics` | DH FK, closed-form + numerical IK, geometric Jacobians, SE(3) maths, robot parameters | `ArmLink`, `JointConfig`, `FrameTree` |
| `dynamics` | joint-space dynamics `M/C/G`, motors, friction, RK4 simulation, identification | `SerialChain`, `RobotDynamics`, `DCMotor` |
| `navigation` | planners, reactive avoidance, odometry/EKF/PF/MCL, mapping/SLAM, routes, sensor processing | `GridPlanner`, `MonteCarloLocalization`, `EKFSLAM`, `PurePursuit` |
| `control` | PID family, MPC, trajectories, adaptive/feedback controllers, safety gate | `PID`, `LinearMPC`, `EmergencyStop` |
| `common` | numerics (Newton/Gauss-Newton/RK4/LS), geometry, validation, units | `Pose2D` |

## Data flow of a typical cycle

```
sensors -> navigation/sensors (filter) -> localization (EKF/PF)
        -> path_planning (global)      -> mapping (grid/SLAM)
        -> route_management (follow)   -> obstacle_avoidance (local)
        -> control/safety (validate, e-stop, rate limit)
        -> control/pid or mpc          -> motors (dynamics/motors)
        -> firmware bridge (ros/ + firmware/ of the monorepo)
```

## Relation to the rest of the monorepo

The `robotics/` package is the algorithmic twin of the ROS 2 stack in
`ros/ros2_ws/`: the same `OmniBaseParams` geometry matches
`thunders_description`, the same omni wheel kinematics appear in the
firmware mixer, and the safety limits mirror the firmware watchdogs.
