package frc.subsystems;

import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.RobotConstants;
import frc.constants.SensorConstants;

/**
 * Limelight-style vision subsystem: estimates the bearing (yaw) and distance
 * to a reflective target, and exposes a helper that checks whether the
 * robot is aimed within tolerance. In simulation the "camera" reports the
 * target placed on the field; values are pure functions of pose so tests
 * can drive them by moving the plant.
 */
public class Vision extends Subsystem {

    private boolean targetVisible = false;
    private double targetYawDeg = 0.0;    // + = target to the robot's left
    private double targetDistanceM = 0.0;

    // Simulated target on the field (m, world frame)
    private double targetX = 5.0;
    private double targetY = 0.0;

    @Override
    public void periodic() {
        var plant = RobotConstants.PLANT;
        double dx = targetX - plant.x;
        double dy = targetY - plant.y;
        targetDistanceM = Math.hypot(dx, dy);
        double bearingWorld = Math.atan2(dy, dx);
        double rel = wrap(bearingWorld - plant.theta);
        targetYawDeg = Math.toDegrees(rel);
        targetVisible = Math.abs(rel) < Math.toRadians(30.0);
    }

    public boolean hasTarget() {
        return targetVisible;
    }

    /** Yaw to the target in degrees (0 = dead ahead). */
    public double getTargetYawDeg() {
        return targetYawDeg;
    }

    public double getTargetDistanceM() {
        return targetDistanceM;
    }

    public boolean aimedAtTarget() {
        return hasTarget() && Math.abs(targetYawDeg) <= SensorConstants.TARGET_TOLERANCE_DEG;
    }

    /** Moves the simulated target (used by tests and auto routines). */
    public void setSimulatedTarget(double worldX, double worldY) {
        targetX = worldX;
        targetY = worldY;
    }

    private static double wrap(double a) {
        while (a > Math.PI) {
            a -= 2.0 * Math.PI;
        }
        while (a < -Math.PI) {
            a += 2.0 * Math.PI;
        }
        return a;
    }
}
