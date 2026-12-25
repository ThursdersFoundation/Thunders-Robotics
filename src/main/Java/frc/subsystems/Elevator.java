package frc.subsystems;

import edu.wpi.first.wpilibj.MotorController;
import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;
import frc.control.MotionController;

/**
 * One-meter elevator with a trapezoidal motion profile: goal in meters,
 * profiled output to the motor, soft limits at both ends.
 */
public class Elevator extends Subsystem {

    private final MotorController motor = new MotorController(MotorConstants.ELEVATOR);
    private final frc.robot.Hardware.SimMotor sim =
            RobotConstants.PLANT.motor(MotorConstants.ELEVATOR);
    private final MotionController motion = new MotionController(
            2.0, 0.05, new MotionController.ProfileConstraints(0.5, 1.0));

    public void setGoalMeters(double m) {
        double clamped = Math.max(RobotConstants.ELEVATOR_MIN_M,
                Math.min(RobotConstants.ELEVATOR_MAX_M, m));
        motion.setGoal(clamped);
    }

    public double getGoalMeters() {
        return motion.getGoal();
    }

    public double getHeightMeters() {
        return sim.position;
    }

    public boolean atGoal(double tolerance) {
        return motion.atGoal(tolerance);
    }

    @Override
    public void periodic() {
        double output = motion.update(getHeightMeters(), 0.02);
        output = Math.max(-MotorConstants.ELEVATOR_MAX_SPEED,
                Math.min(MotorConstants.ELEVATOR_MAX_SPEED, output));
        motor.set(output);
        sim.output = motor.get();
    }

    public void stop() {
        motor.stopMotor();
        sim.output = 0.0;
    }
}
