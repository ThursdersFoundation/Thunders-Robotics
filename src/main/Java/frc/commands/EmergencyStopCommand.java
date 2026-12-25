package frc.commands;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.RobotState;
import frc.subsystems.Arm;
import frc.subsystems.Drivetrain;
import frc.subsystems.Elevator;
import frc.subsystems.Intake;
import frc.subsystems.Shooter;

/**
 * Safety command: latches the emergency-stop state and halts every
 * subsystem output. Scheduling it cancels conflicting commands through the
 * scheduler's requirement preemption.
 */
public class EmergencyStopCommand extends Command {

    private final Drivetrain drivetrain;
    private final Arm arm;
    private final Elevator elevator;
    private final Intake intake;
    private final Shooter shooter;

    public EmergencyStopCommand(Drivetrain drivetrain, Arm arm, Elevator elevator,
                               Intake intake, Shooter shooter) {
        super(drivetrain, arm, elevator, intake, shooter);
        this.drivetrain = drivetrain;
        this.arm = arm;
        this.elevator = elevator;
        this.intake = intake;
        this.shooter = shooter;
    }

    @Override
    public void initialize() {
        RobotState.setEmergencyStop(true);
    }

    @Override
    public void execute() {
        drivetrain.stop();
        arm.stop();
        elevator.stop();
        intake.stop();
        shooter.stop();
    }

    @Override
    public boolean isFinished() {
        return false;   // latches until the robot is disabled
    }

    @Override
    public void end(boolean interrupted) {
        // e-stop stays latched; it clears only via RobotState.reset()
    }

    @Override
    public String getName() {
        return "EmergencyStopCommand";
    }
}
