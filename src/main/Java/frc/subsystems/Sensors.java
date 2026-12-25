package frc.subsystems;

import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.RobotConstants;
import frc.constants.SensorConstants;
import frc.sensors.DistanceSensor;
import frc.sensors.Encoder;
import frc.sensors.Gyroscope;
import frc.sensors.IMU;

/**
 * Aggregated sensor hub: exposes the gyro, IMU, front distance sensor and
 * drive encoders through one subsystem, plus battery monitoring used by the
 * safety layer.
 */
public class Sensors extends Subsystem {

    private final Gyroscope gyro = new Gyroscope();
    private final IMU imu = new IMU();
    private final DistanceSensor front = new DistanceSensor();
    private final Encoder[] driveEncoders = {
            new Encoder("front_left"), new Encoder("front_right"),
            new Encoder("back_left"), new Encoder("back_right")
    };

    @Override
    public void periodic() {
        imu.update(0.02);
    }

    public Gyroscope getGyro() {
        return gyro;
    }

    public IMU getImu() {
        return imu;
    }

    public DistanceSensor getFrontDistance() {
        return front;
    }

    public Encoder[] getDriveEncoders() {
        return driveEncoders;
    }

    public double getBatteryVoltage() {
        return RobotConstants.PLANT.batteryVoltage;
    }

    public boolean batteryLow() {
        return getBatteryVoltage() <= SensorConstants.BATTERY_MIN_V;
    }

    /** True when an obstacle is within the sonar threshold. */
    public boolean obstacleNear() {
        return front.obstacleDetected();
    }
}
