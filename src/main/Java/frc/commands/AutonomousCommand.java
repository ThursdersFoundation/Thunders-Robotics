package frc.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

import frc.autonomous.AutoRoutine;
import frc.robot.RobotState;
import frc.subsystems.Drivetrain;
import frc.subsystems.Intake;
import frc.subsystems.Shooter;

/**
 * Autonomous command: runs the selected auto routine (score, taxi or a full
 * path-following routine) and finishes when the routine completes or the
 * match time runs out.
 */
public class AutonomousCommand extends SequentialCommandGroup {

    private final AutoRoutine routine;

    public AutonomousCommand(AutoRoutine routine, Drivetrain drivetrain,
                             Intake intake, Shooter shooter) {
        super(routine.build(drivetrain, intake, shooter));
        this.routine = routine;
    }

    public AutoRoutine getRoutine() {
        return routine;
    }

    @Override
    public String getName() {
        return "AutonomousCommand[" + routine.getName() + "]";
    }

    /** Factory: the routine chosen by the dashboard/field data. */
    public static AutonomousCommand fromSelection(String name, Drivetrain drivetrain,
                                                  Intake intake, Shooter shooter) {
        AutoRoutine routine = AutoRoutine.library().getOrDefault(
                name, AutoRoutine.taxi());
        return new AutonomousCommand(routine, drivetrain, intake, shooter);
    }

    /** Whether the auto phase has fully completed. */
    public boolean complete() {
        return isFinished() || RobotState.isAutonomousDone();
    }
}
