package frc.commands;

import edu.wpi.first.wpilibj2.command.Command;

import frc.subsystems.Intake;

/**
 * Runs the intake rollers until a piece is captured (or ejects it when
 * reversed).
 */
public class IntakeCommand extends Command {

    private final Intake intake;
    private final boolean reverse;

    public IntakeCommand(Intake intake) {
        this(intake, false);
    }

    public IntakeCommand(Intake intake, boolean reverse) {
        super(intake);
        this.intake = intake;
        this.reverse = reverse;
    }

    @Override
    public void execute() {
        intake.run(reverse ? -1.0 : 1.0);
    }

    @Override
    public boolean isFinished() {
        return !reverse && intake.hasPiece();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
    }

    @Override
    public String getName() {
        return reverse ? "OuttakeCommand" : "IntakeCommand";
    }
}
