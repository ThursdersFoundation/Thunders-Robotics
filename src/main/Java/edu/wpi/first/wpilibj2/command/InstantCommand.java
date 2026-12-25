package edu.wpi.first.wpilibj2.command;

/** Runs a one-shot action and finishes immediately. */
public class InstantCommand extends Command {

    private final Runnable action;

    public InstantCommand(Runnable action, Subsystem... requirements) {
        super(requirements);
        this.action = action;
    }

    @Override
    public void initialize() {
        action.run();
    }

    @Override
    public boolean isFinished() {
        return true;
    }

    @Override
    public String getName() {
        return "InstantCommand";
    }
}
