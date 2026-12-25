package frc.sensors;

import edu.wpi.first.wpilibj.interfaces.Gyro;
import edu.wpi.first.wpilibj.PIDSource;

import frc.constants.RobotConstants;
import frc.constants.SensorConstants;

/**
 * Gyroscope backed by the simulated plant: yaw angle and rate track the
 * true robot heading, with a configurable slow drift for realism.
 */
public class Gyroscope implements Gyro {

    /** Simulated extra drift (rad/s) added to the true rate. */
    private double driftRadPerSec = 0.0;
    private double biasOffset = 0.0;

    @Override
    public double getAngle() {
        return Math.toDegrees(RobotConstants.PLANT.gyroAngle + biasOffset);
    }

    /** Angle in radians — used by kinematics that prefer SI units. */
    public double getAngleRad() {
        return RobotConstants.PLANT.gyroAngle + biasOffset;
    }

    @Override
    public double getRate() {
        return Math.toDegrees(RobotConstants.PLANT.gyroRate);
    }

    public double getRateRad() {
        return RobotConstants.PLANT.gyroRate;
    }

    @Override
    public void reset() {
        biasOffset = -RobotConstants.PLANT.gyroAngle;
        driftRadPerSec = 0.0;
    }

    @Override
    public void calibrate() {
        driftRadPerSec = Math.toRadians(SensorConstants.GYRO_DRIFT_DEG_PER_HR / 3600.0);
    }

    @Override
    public PIDSource asPIDSource() {
        return () -> getAngle();
    }

    public double getDriftRadPerSec() {
        return driftRadPerSec;
    }
}
