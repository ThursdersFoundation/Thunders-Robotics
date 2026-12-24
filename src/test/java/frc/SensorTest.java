package frc;

import frc.constants.RobotConstants;
import frc.sensors.Encoder;
import frc.sensors.DistanceSensor;
import frc.sensors.Gyroscope;
import frc.sensors.IMU;
import frc.tests.Assertions;

/** Sensor subsystem tests against the simulated plant. */
public class SensorTest {

    public static void main(String[] args) {
        Assertions.reset();
        var plant = RobotConstants.PLANT;

        // gyro tracks plant yaw and reset() zeroes it
        plant.gyroAngle = Math.PI / 4;
        Gyroscope gyro = new Gyroscope();
        Assertions.checkEquals(Math.PI / 4, gyro.getAngleRad(), 1e-9, "gyro reads plant yaw");
        gyro.reset();
        Assertions.checkEquals(0.0, gyro.getAngleRad(), 1e-9, "gyro reset zeroes yaw");

        // encoder counts a quarter turn of the wheel
        Encoder enc = new Encoder("front_left");
        enc.reset();
        plant.motor("front_left").position = Math.PI / 2;
        Assertions.checkEquals(Math.PI / 2, enc.getPosition(), 1e-9, "encoder position (rad)");
        Assertions.checkEquals(Math.PI / 2 * 0.04, enc.getDistance(), 1e-9, "encoder distance (m)");

        // distance sensor clamps to the HC-SR04 range
        plant.distanceFront = 0.001;
        DistanceSensor sonar = new DistanceSensor();
        Assertions.checkEquals(0.02, sonar.getDistanceMeters(), 1e-9, "sonar clamps low");
        plant.distanceFront = 9.0;
        Assertions.checkEquals(4.0, sonar.getDistanceMeters(), 1e-9, "sonar clamps high");
        plant.distanceFront = 0.3;
        Assertions.check(sonar.obstacleDetected(), "sonar detects near obstacle");
        plant.distanceFront = 2.0;

        // IMU yaw wraps to [-pi, pi]
        IMU imu = new IMU();
        plant.gyroAngle = 3.0 * Math.PI;    // ~ 9.42 rad
        Assertions.check(imu.getYawRad() >= -Math.PI - 1e-9 && imu.getYawRad() <= Math.PI + 1e-9,
                "IMU yaw wrapped, got " + imu.getYawRad());

        Assertions.report("SensorTest");
    }
}
