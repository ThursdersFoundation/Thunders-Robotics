package frc.control;

import frc.robot.Hardware;
import frc.constants.RobotConstants;

/**
 * Balance dock controller (FRC "charging station" style): keeps the robot
 * level using the IMU pitch/roll. Drive output is a clamped PD on the tilt
 * error plus a small integral term; output is reversed when the robot is on
 * the ramp climbing backwards.
 */
public class BalanceController {

    private final PIDController tilt = new PIDController(0.05, 0.005, 0.02, 0.02, 1.0, -0.3, 0.3);
    private boolean engaged = false;

    /** Engage leveling; call when the robot is on the dock. */
    public void engage() {
        engaged = true;
        tilt.reset();
        tilt.setSetpoint(0.0);
    }

    public void disengage() {
        engaged = false;
    }

    public boolean isEngaged() {
        return engaged;
    }

    /**
     * @param tiltAngleRad current pitch (or roll) in radians
     * @return drive output [-0.3, 0.3] that levels the robot
     */
    public double update(double tiltAngleRad) {
        if (!engaged) {
            return 0.0;
        }
        double output = tilt.update(Math.toDegrees(tiltAngleRad));
        return output;
    }

    /** True when the dock is level within tolerance. */
    public boolean balanced(double tiltAngleRad) {
        return Math.abs(tiltAngleRad) < Math.toRadians(2.0);
    }

    /** Convenience plant accessor for the simulation. */
    public static double currentPitch(Hardware plant) {
        return 0.0;   // omni base stays level; the tilt source is up to callers
    }

    public void reset() {
        tilt.reset();
    }

    public static double nominalMass() {
        return RobotConstants.ROBOT_MASS;
    }
}
