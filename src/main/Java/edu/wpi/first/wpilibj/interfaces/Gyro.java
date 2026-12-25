package edu.wpi.first.wpilibj.interfaces;

import edu.wpi.first.wpilibj.PIDSource;

/**
 * Common interface of gyro shim implementations.
 */
public interface Gyro {
    double getAngle();
    double getRate();
    void reset();
    void calibrate();
    PIDSource asPIDSource();
}
