package frc.sensors;

import frc.constants.RobotConstants;
import frc.constants.SensorConstants;

/**
 * HC-SR04 style time-of-flight ranger on the front of the robot; reading is
 * clamped to the sensor's operating range.
 */
public class DistanceSensor {

    public double getDistanceMeters() {
        double d = RobotConstants.PLANT.distanceFront;
        if (d < SensorConstants.SONAR_MIN_M) {
            return SensorConstants.SONAR_MIN_M;
        }
        if (d > SensorConstants.SONAR_MAX_M) {
            return SensorConstants.SONAR_MAX_M;
        }
        return d;
    }

    /** True when an obstacle is closer than the configured threshold. */
    public boolean obstacleDetected() {
        return getDistanceMeters() <= SensorConstants.OBSTACLE_DISTANCE_M;
    }
}
