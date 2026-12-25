package frc.subsystems;

import edu.wpi.first.wpilibj.MotorController;
import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;
import frc.control.PIDController;

/**
 * Single-joint arm: PID holds position in degrees; limits are enforced in
 * software and a small feed-forward compensates gravity near horizontal.
 */
public class Arm extends Subsystem {

    private final MotorController motor = new MotorController(MotorConstants.ARM);
    private final frc.robot.Hardware.SimMotor sim =
            RobotConstants.PLANT.motor(MotorConstants.ARM);
    private final PIDController pid =
            new PIDController(0.04, 0.0, 0.004, 0.02, 1.0, -MotorConstants.ARM_MAX_SPEED,
                              MotorConstants.ARM_MAX_SPEED);

    private double targetDeg = RobotConstants.ARM_HOME_DEG;

    public void setTargetDegrees(double deg) {
        targetDeg = clampArm(deg);
    }

    public double getTargetDegrees() {
        return targetDeg;
    }

    /** Current arm angle (deg) from the simulated encoder. */
    public double getAngleDegrees() {
        return Math.toDegrees(sim.position);
    }

    public void hold() {
        setTargetDegrees(getAngleDegrees());
    }

    public boolean atTarget(double toleranceDeg) {
        return Math.abs(getAngleDegrees() - targetDeg) <= toleranceDeg;
    }

    @Override
    public void periodic() {
        pid.setSetpoint(targetDeg);
        double output = pid.update(getAngleDegrees());
        // gravity feed-forward: strongest near 0° (horizontal)
        output += 0.05 * Math.cos(Math.toRadians(getAngleDegrees()));
        motor.set(output);
        sim.output = motor.get();
    }

    public void stop() {
        motor.stopMotor();
        sim.output = 0.0;
    }

    private double clampArm(double deg) {
        return Math.max(MotorConstants.ARM_MIN_DEG, Math.min(MotorConstants.ARM_MAX_DEG, deg));
    }
}
