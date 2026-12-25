package frc.subsystems;

import edu.wpi.first.wpilibj.MotorController;
import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;
import frc.robot.Hardware;
import frc.sensors.Encoder;
import frc.sensors.Gyroscope;

/**
 * Omni-drive (4 wheels, X config at 45°) subsystem. Offers a field-centric
 * {@link #driveMetersPerSec} API used by commands and teleop, and publishes
 * odometry from wheel encoders + gyro. Wheel mix (r = wheel radius, L =
 * wheel distance):
 *
 * <pre>
 * vx = r/4 * (w1 + w2 + w3 + w4)
 * vy = r/4 * (w1 - w2 - w3 + w4)
 * ω  = r/(4L) * (w1 - w2 + w3 - w4)
 * </pre>
 */
public class Drivetrain extends Subsystem {

    private final Hardware plant = RobotConstants.PLANT;

    private final MotorController frontLeft =
            new MotorController(MotorConstants.FRONT_LEFT);
    private final MotorController frontRight =
            new MotorController(MotorConstants.FRONT_RIGHT);
    private final MotorController backLeft =
            new MotorController(MotorConstants.BACK_LEFT);
    private final MotorController backRight =
            new MotorController(MotorConstants.BACK_RIGHT);

    private final Encoder[] encoders = {
            new Encoder(MotorConstants.FRONT_LEFT),
            new Encoder(MotorConstants.FRONT_RIGHT),
            new Encoder(MotorConstants.BACK_LEFT),
            new Encoder(MotorConstants.BACK_RIGHT)
    };

    private final Gyroscope gyro = new Gyroscope();

    private double vxDesired, vyDesired, omegaDesired;   // m/s, m/s, rad/s
    private double odometryX, odometryY, odometryTheta;

    /** Wheels indices used by the inverse mix. */
    private static final int FL = 0, FR = 1, BL = 2, BR = 3;

    /** Field-centric velocity command in m/s and rad/s. */
    public void driveMetersPerSec(double vx, double vy, double omega) {
        vxDesired = clampAbs(vx, RobotConstants.MAX_SPEED);
        vyDesired = clampAbs(vy, RobotConstants.MAX_SPEED);
        omegaDesired = clampAbs(omega, RobotConstants.MAX_ANGULAR_SPEED);
        // rotate into body frame using gyro yaw
        double yaw = gyro.getAngleRad();
        double cos = Math.cos(yaw);
        double sin = Math.sin(yaw);
        double bodyVx = vxDesired * cos + vyDesired * sin;
        double bodyVy = -vxDesired * sin + vyDesired * cos;
        // inverse omni mix: wheel speeds (rad/s)
        double r = RobotConstants.WHEEL_RADIUS;
        double l = RobotConstants.WHEEL_DIST;
        double w1 = (bodyVx + bodyVy + omega * l) / r;
        double w2 = (bodyVx - bodyVy - omega * l) / r;
        double w3 = (bodyVx - bodyVy + omega * l) / r;
        double w4 = (bodyVx + bodyVy - omega * l) / r;
        setWheelOutputs(w1 / MotorConstants.MAX_WHEEL_SPEED,
                        w2 / MotorConstants.MAX_WHEEL_SPEED,
                        w3 / MotorConstants.MAX_WHEEL_SPEED,
                        w4 / MotorConstants.MAX_WHEEL_SPEED);
    }

    private void setWheelOutputs(double a, double b, double c, double d) {
        double scale = 1.0 / Math.max(1.0,
                Math.max(Math.max(Math.abs(a), Math.abs(b)),
                         Math.max(Math.abs(c), Math.abs(d))));
        frontLeft.set(a * scale);
        frontRight.set(b * scale);
        backLeft.set(c * scale);
        backRight.set(d * scale);
        plant.motor(MotorConstants.FRONT_LEFT).output = frontLeft.get();
        plant.motor(MotorConstants.FRONT_RIGHT).output = frontRight.get();
        plant.motor(MotorConstants.BACK_LEFT).output = backLeft.get();
        plant.motor(MotorConstants.BACK_RIGHT).output = backRight.get();
    }

    public void stop() {
        setWheelOutputs(0, 0, 0, 0);
        vxDesired = 0;
        vyDesired = 0;
        omegaDesired = 0;
    }

    /** Raw wheel outputs (for logging/dashboards). */
    public double[] getWheelOutputs() {
        return new double[]{frontLeft.get(), frontRight.get(),
                            backLeft.get(), backRight.get()};
    }

    public double getVx() {
        return plant.vx;
    }

    public double getVy() {
        return plant.vy;
    }

    public double getOmega() {
        return plant.omega;
    }

    public Gyroscope getGyro() {
        return gyro;
    }

    public Encoder[] getEncoders() {
        return encoders;
    }

    /** Pose estimated by the wheel odometry (updated in periodic). */
    public double[] getOdometryPose() {
        return new double[]{odometryX, odometryY, odometryTheta};
    }

    public void resetOdometry() {
        odometryX = 0;
        odometryY = 0;
        odometryTheta = 0;
        for (Encoder e : encoders) {
            e.reset();
        }
        gyro.reset();
    }

    @Override
    public void periodic() {
        // forward kinematics from measured wheel velocities
        double r = RobotConstants.WHEEL_RADIUS;
        double l = RobotConstants.WHEEL_DIST;
        double[] w = {encoders[FL].getVelocity(), encoders[FR].getVelocity(),
                      encoders[BL].getVelocity(), encoders[BR].getVelocity()};
        double vx = (r / 4.0) * (w[FL] + w[FR] + w[BL] + w[BR]);
        double vy = (r / 4.0) * (w[FL] - w[FR] - w[BL] + w[BR]);
        double omega = (r / (4.0 * l)) * (w[FL] - w[FR] + w[BL] - w[BR]);
        double theta = odometryTheta;
        double cos = Math.cos(theta);
        double sin = Math.sin(theta);
        odometryX += (vx * cos - vy * sin) * 0.02;
        odometryY += (vx * sin + vy * cos) * 0.02;
        odometryTheta += omega * 0.02;
    }

    private static double clampAbs(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }
}
