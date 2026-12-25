package frc.constants;

/** Motor channel, gearing and limit constants. */
public final class MotorConstants {

    private MotorConstants() {
    }

    // Drive motors (simulated names — hardware map lives in Hardware.java)
    public static final String FRONT_LEFT = "front_left";
    public static final String FRONT_RIGHT = "front_right";
    public static final String BACK_LEFT = "back_left";
    public static final String BACK_RIGHT = "back_right";

    // Mechanism motors
    public static final String ARM = "arm";
    public static final String ELEVATOR = "elevator";
    public static final String INTAKE_LEFT = "intake_left";
    public static final String INTAKE_RIGHT = "intake_right";
    public static final String SHOOTER_LEFT = "shooter_left";
    public static final String SHOOTER_RIGHT = "shooter_right";

    // Gearing & response
    public static final double GEAR_RATIO = 30.0;            // 30:1 gearbox
    public static final double MAX_WHEEL_SPEED = 9.7;       // rad/s at wheel
    public static final double MOTOR_TIME_CONSTANT = 0.15;  // s

    // Mechanism limits
    public static final double ARM_MIN_DEG = -10.0;
    public static final double ARM_MAX_DEG = 95.0;
    public static final double ARM_MAX_SPEED = 0.5;         // output [-0.5, 0.5]
    public static final double ELEVATOR_MAX_SPEED = 0.6;
    public static final double INTAKE_SPEED = 0.7;
    public static final double SHOOTER_SPEED = 1.0;

    // Current limits (A)
    public static final double DRIVE_CURRENT_LIMIT = 40.0;
    public static final double MECHANISM_CURRENT_LIMIT = 25.0;

    /** Simulation of a brushed DC motor torque curve (linear drop). */
    public static double torqueAt(double output, double speedFraction) {
        return output * (1.0 - Math.abs(speedFraction)) * 2.0;   // N·m
    }
}
