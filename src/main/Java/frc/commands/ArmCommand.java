package frc.commands;

import edu.wpi.first.wpilibj2.command.Command;

import frc.constants.RobotConstants;
import frc.subsystems.Arm;
import frc.subsystems.Elevator;

/**
 * Moves the arm to a preset (home, extended, custom degrees) and optionally
 * the elevator to a height, finishing when both are within tolerance.
 */
public class ArmCommand extends Command {

    private final Arm arm;
    private final Elevator elevator;
    private final double armTargetDeg;
    private final double elevatorTargetM;
    private final boolean moveElevator;

    public ArmCommand(Arm arm, double targetDeg) {
        this(arm, null, targetDeg, 0.0, false);
    }

    public ArmCommand(Arm arm, Elevator elevator, double targetDeg, double elevatorM) {
        this(arm, elevator, targetDeg, elevatorM, true);
    }

    private ArmCommand(Arm arm, Elevator elevator, double targetDeg,
                       double elevatorM, boolean moveElevator) {
        super(arm);
        this.arm = arm;
        this.elevator = elevator;
        this.armTargetDeg = targetDeg;
        this.elevatorTargetM = elevatorM;
        this.moveElevator = moveElevator;
    }

    @Override
    public void initialize() {
        arm.setTargetDegrees(armTargetDeg);
        if (moveElevator && elevator != null) {
            elevator.setGoalMeters(elevatorTargetM);
        }
    }

    @Override
    public boolean isFinished() {
        boolean armDone = arm.atTarget(2.0);
        boolean elevatorDone = !moveElevator
                || elevator == null
                || elevator.atGoal(0.05);
        return armDone && elevatorDone;
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted) {
            arm.hold();
        }
    }

    public static double home() {
        return RobotConstants.ARM_HOME_DEG;
    }

    public static double extended() {
        return RobotConstants.ARM_EXTENDED_DEG;
    }
}
