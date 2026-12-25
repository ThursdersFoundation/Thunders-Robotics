package edu.wpi.first.wpilibj2.command;

import java.util.Set;

/**
 * A robot action: runs from {@link #initialize()} until {@link #isFinished()},
 * on a subsystem the scheduler keeps exclusive.
 */
public abstract class Command {

    private final Set<Subsystem> requirements;
    private double timeoutSeconds = -1.0;
    private double elapsedSeconds = 0.0;

    protected Command(Subsystem... requirements) {
        this.requirements = Set.of(requirements);
    }

    public Set<Subsystem> getRequirements() {
        return requirements;
    }

    public String getName() {
        return getClass().getSimpleName();
    }

    public Command withTimeout(double seconds) {
        this.timeoutSeconds = seconds;
        return this;
    }

    void setElapsed(double seconds) {
        this.elapsedSeconds = seconds;
    }

    boolean timedOut() {
        return timeoutSeconds > 0 && elapsedSeconds >= timeoutSeconds;
    }

    public void initialize() { }
    public void execute() { }
    public boolean isFinished() {
        return false;
    }
    public void end(boolean interrupted) { }

    /** Decorator: run this command in parallel with another. */
    public ParallelCommandGroup alongWith(Command other) {
        return new ParallelCommandGroup(this, other);
    }

    /** Decorator: run this command, then another. */
    public SequentialCommandGroup andThen(Command next) {
        return new SequentialCommandGroup(this, next);
    }

    public Command beforeStarting(Command first) {
        return new SequentialCommandGroup(first, this);
    }

    /** Schedule this command on the shared scheduler. */
    public void schedule() {
        CommandScheduler.getInstance().schedule(this);
    }

    public void cancel() {
        CommandScheduler.getInstance().cancel(this);
    }

    public boolean isScheduled() {
        return CommandScheduler.getInstance().isScheduled(this);
    }
}
