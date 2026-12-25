package edu.wpi.first.wpilibj;

/**
 * Motor controller shim over the simulated hardware backend. PWM output is
 * saturated to [-1, 1]; the physical response lives in
 * {@link frc.robot.Hardware}.
 */
public class MotorController {

    private final String name;
    private double setpoint = 0.0;

    public MotorController(String name) {
        this.name = name;
    }

    public void set(double speed) {
        setpoint = clamp(speed);
    }

    public double get() {
        return setpoint;
    }

    public void stopMotor() {
        set(0.0);
    }

    public String getName() {
        return name;
    }

    private double clamp(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }
}
