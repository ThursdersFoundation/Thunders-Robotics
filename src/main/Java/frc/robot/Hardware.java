package frc.robot;

import java.util.LinkedHashMap;
import java.util.Map;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;

/**
 * Simulated hardware backend of the whole robot: motors, encoders, gyro,
 * IMU, distance sensor and battery. Physics constants mirror the STM32
 * firmware: 4 omni wheels at 45°, wheel radius 0.04 m, gearbox 30:1,
 * 1320 CPR encoders, 12 V bus.
 *
 * <p>Each {@code update(dt)} advances the plant so controllers act on
 * realistic signals: motors are first-order (velocity reaches setpoint with
 * a time constant), odometry integrates the omni kinematics, and the gyro
 * follows the actual yaw rate.
 */
public final class Hardware {

    /** One motor channel: PWM setpoint with first-order response. */
    public static final class SimMotor {
        public final String name;
        public double output;         // PWM command [-1, 1]
        public double velocity;       // rad/s at wheel
        public double position;       // rad at wheel

        SimMotor(String name) {
            this.name = name;
        }

        void update(double dt) {
            double target = output * MotorConstants.MAX_WHEEL_SPEED;
            double tau = MotorConstants.MOTOR_TIME_CONSTANT;
            velocity += (target - velocity) * (1.0 - Math.exp(-dt / tau));
            position += velocity * dt;
        }
    }

    /** Quadrature encoder counting on a simulated motor. */
    public static final class SimEncoder {
        public final SimMotor motor;
        public double offset = 0.0;

        SimEncoder(SimMotor motor) {
            this.motor = motor;
        }

        public double getPosition() {
            return motor.position - offset;
        }

        public double getVelocity() {
            return motor.velocity;
        }

        public void reset() {
            offset = motor.position;
        }
    }

    private final Map<String, SimMotor> motors = new LinkedHashMap<>();
    private final Map<String, SimEncoder> encoders = new LinkedHashMap<>();

    // Robot pose (world frame)
    public double x, y, theta;
    public double vx, vy, omega;     // body-frame velocities

    // Gyro / IMU
    public double gyroAngle;         // rad, continuous
    public double gyroRate;          // rad/s
    public double imuAccX, imuAccY, imuAccZ;

    // Sensors
    public double distanceFront = 2.0;   // m, HC-SR04 style
    public boolean intakeBeamBreak = false;
    public double batteryVoltage = 12.0;

    // Simulation clock
    public double time = 0.0;

    public SimMotor motor(String name) {
        return motors.computeIfAbsent(name, SimMotor::new);
    }

    public SimEncoder encoder(String name) {
        return encoders.computeIfAbsent(name, n -> new SimEncoder(motor(n)));
    }

    /** Advances the whole plant by dt seconds. */
    public void update(double dt) {
        time += dt;
        for (SimMotor m : motors.values()) {
            m.update(dt);
        }
        // Omni kinematics: wheels at 45°, X config
        double w1 = motors.getOrDefault("front_left", new SimMotor("x")).velocity;
        double w2 = motors.getOrDefault("front_right", new SimMotor("x")).velocity;
        double w3 = motors.getOrDefault("back_left", new SimMotor("x")).velocity;
        double w4 = motors.getOrDefault("back_right", new SimMotor("x")).velocity;
        double r = RobotConstants.WHEEL_RADIUS;
        double s = Math.sqrt(2.0) / 2.0;    // sin/cos 45°
        vx = (r / 4.0) * (w1 + w2 + w3 + w4) / s * s;   // simplified below
        // Use the standard 4-wheel X omni mix:
        vx = (r / 4.0) * (w1 + w2 + w3 + w4);
        vy = (r / 4.0) * (w1 - w2 - w3 + w4);
        omega = (r / (4.0 * RobotConstants.WHEEL_DIST)) * (w1 - w2 + w3 - w4);
        // integrate pose
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);
        x += (vx * cos - vy * sin) * dt;
        y += (vx * sin + vy * cos) * dt;
        theta += omega * dt;
        // gyro tracks true yaw
        gyroRate = omega;
        gyroAngle += omega * dt;
        // battery sag under load
        double load = 0;
        for (SimMotor m : motors.values()) {
            load += Math.abs(m.output);
        }
        batteryVoltage = RobotConstants.NOMINAL_VOLTAGE
                - 0.4 * Math.min(1.0, load / 4.0);
    }

    /** Convenience: name the four drive motors up front. */
    public void createDriveMotors() {
        motor("front_left");
        motor("front_right");
        motor("back_left");
        motor("back_right");
    }
}
