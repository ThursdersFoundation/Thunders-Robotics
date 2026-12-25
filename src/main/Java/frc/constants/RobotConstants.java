package frc.constants;

import frc.robot.Hardware;

/** Robot-wide physical constants of the Thunders robot. */
public final class RobotConstants {

    private RobotConstants() {
    }

    // Physical dimensions (m) — matches firmware/stm32
    public static final double WHEEL_RADIUS = 0.04;
    public static final double WHEEL_DIST = 0.30;          // L in the omni mix
    public static final double ROBOT_MASS = 12.0;          // kg
    public static final double ROBOT_LENGTH = 0.45;
    public static final double ROBOT_WIDTH = 0.45;

    // Power
    public static final double NOMINAL_VOLTAGE = 12.0;
    public static final double LOW_BATTERY_VOLTAGE = 10.5;

    // Control loop
    public static final double LOOP_PERIOD = 0.02;        // 50 Hz
    public static final double CONTROL_VOLTAGE = 12.0;

    // Safety limits
    public static final double MAX_SPEED = 2.0;           // m/s
    public static final double MAX_ANGULAR_SPEED = 3.0;   // rad/s
    public static final double MAX_ACCELERATION = 3.0;    // m/s^2

    // State thresholds used across subsystems
    public static final double ARM_HOME_DEG = 0.0;
    public static final double ARM_EXTENDED_DEG = 90.0;
    public static final double ELEVATOR_MIN_M = 0.0;
    public static final double ELEVATOR_MAX_M = 1.2;
    public static final double INTAKE_SENSOR_DISTANCE_M = 0.15;

    /** Shared simulated plant (single hardware backend for the robot). */
    public static final Hardware PLANT = new Hardware();

    /** Runge-Kutta-free alias so callers see a domain name. */
    public static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
