package frc.sensors;

import frc.constants.RobotConstants;
import frc.constants.SensorConstants;

/**
 * MPU6050-style IMU: yaw (gyro-integrated), body accelerations and a
 * complementary-filter roll/pitch estimate. All signals come from the
 * simulated plant.
 */
public class IMU {

    private double yawOffset = 0.0;
    private double roll = 0.0;
    private double pitch = 0.0;

    /** Yaw in degrees (continuous). */
    public double getYawDeg() {
        return Math.toDegrees(RobotConstants.PLANT.gyroAngle + yawOffset);
    }

    /** Yaw in radians, wrapped to [-pi, pi]. */
    public double getYawRad() {
        double a = RobotConstants.PLANT.gyroAngle + yawOffset;
        double wrapped = a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
        return wrapped;
    }

    public double getYawRateRad() {
        return RobotConstants.PLANT.gyroRate;
    }

    public double getAccX() {
        return RobotConstants.PLANT.imuAccX;
    }

    public double getAccY() {
        return RobotConstants.PLANT.imuAccY;
    }

    public double getAccZ() {
        return RobotConstants.PLANT.imuAccZ;
    }

    /**
     * Complementary filter update for roll/pitch (α from constants): the
     * gyro rate dominates short-term, accelerometer corrects long-term.
     */
    public void update(double dt) {
        double alpha = SensorConstants.IMU_ALPHA;
        double gyroRollRate = 0.0;   // omni base: negligible body rotation
        double gyroPitchRate = 0.0;
        double accRoll = Math.atan2(getAccY(), Math.hypot(getAccX(), getAccZ()));
        double accPitch = Math.atan2(-getAccX(), Math.hypot(getAccY(), getAccZ()));
        roll = alpha * (roll + gyroRollRate * dt) + (1.0 - alpha) * accRoll;
        pitch = alpha * (pitch + gyroPitchRate * dt) + (1.0 - alpha) * accPitch;
    }

    public double getRoll() {
        return roll;
    }

    public double getPitch() {
        return pitch;
    }

    public void reset() {
        yawOffset = -RobotConstants.PLANT.gyroAngle;
        roll = 0.0;
        pitch = 0.0;
    }
}
