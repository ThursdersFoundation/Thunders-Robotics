# examples/mobile_robot

## differential_drive.py

End-to-end mobile robot demo tying the library together:

```
GridPlanner (A* + inflation)  ->  TrapezoidalProfile (timing)
      ->  PurePursuit (steering)  ->  unicycle truth model
      ->  DiffDriveOdometry (noisy wheels)  ->  PoseEKF (GPS-style fixes)
```

Run it:

```bash
python3 robotics/examples/mobile_robot/differential_drive.py
```

Expected output: the planned route around the wall, the mission duration and
a final comparison of ground truth vs wheel odometry vs EKF fusion - the EKF
error is consistently several times smaller than dead reckoning.
