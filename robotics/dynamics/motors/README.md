# dynamics/motors

Actuator models used to size and simulate the Thunders drivetrain.

## Modules

| Module | Contents |
| --- | --- |
| `dc_motor_model.py` | `DCMotorParams` / `DCMotor`: electrical + mechanical state-space, RK4 stepping, `steady_state_speed`, stall torque, no-load speed, torque-speed curve |
| `servo_motor_model.py` | rate-limited second-order closed-loop position servo with deadband; `simulate` over command sequences |
| `stepper_motor_model.py` | step geometry + microstepping, interpolated pull-out torque envelope, `can_execute`, step-sequence simulation |
| `motor_torque.py` | gearbox transforms, reflected inertia, RMS torque, thermal duty check, required motor torque |

## Sizing workflow

1. Compute joint torques from the trajectory (`forces.torque_calculation`).
2. Map through `gearbox_output` / `required_motor_torque`.
3. Check `thermal_check(rms <= continuous, peak <= peak_rating)`.
4. Verify the peak speed stays inside the DC motor torque-speed envelope.
