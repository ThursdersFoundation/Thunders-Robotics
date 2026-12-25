package frc.subsystems;

import edu.wpi.first.wpilibj.MotorController;
import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;
import frc.control.PIDController;

/**
 * Two-wheel flywheel shooter with an adjustable hood: wheels spin to a
 * velocity target under PID, the hood picks a launch angle.
 */
public class Shooter extends Subsystem {

    private final MotorController left = new MotorController(MotorConstants.SHOOTER_LEFT);
    private final MotorController right = new MotorController(MotorConstants.SHOOTER_RIGHT);
    private final frc.robot.Hardware.SimMotor simLeft =
            RobotConstants.PLANT.motor(MotorConstants.SHOOTER_LEFT);
    private final frc.robot.Hardware.SimMotor simRight =
            RobotConstants.PLANT.motor(MotorConstants.SHOOTER_RIGHT);
    private final PIDController wheelPid = new PIDController(0.02, 0.0, 0.001, 0.02);

    private double targetRps = 0.0;
    private double hoodAngleDeg = 30.0;

    /** Target wheel speed in revolutions per second. */
    public void setWheelSpeedRps(double rps) {
        targetRps = Math.max(0.0, rps);
        wheelPid.setSetpoint(targetRps);
    }

    public double getWheelSpeedRps() {
        return simLeft.velocity / (2.0 * Math.PI);
    }

    public void setHoodAngleDegrees(double deg) {
        hoodAngleDeg = Math.max(10.0, Math.min(60.0, deg));
    }

    public double getHoodAngleDegrees() {
        return hoodAngleDeg;
    }

    public boolean atSpeed(double toleranceRps) {
        return Math.abs(getWheelSpeedRps() - targetRps) <= toleranceRps;
    }

    @Override
    public void periodic() {
        double output = wheelPid.update(getWheelSpeedRps());
        left.set(output);
        right.set(output);
        simLeft.output = left.get();
        simRight.output = right.get();
    }

    public void stop() {
        targetRps = 0.0;
        wheelPid.setSetpoint(0.0);
        left.stopMotor();
        right.stopMotor();
        simLeft.output = 0.0;
        simRight.output = 0.0;
    }
}
