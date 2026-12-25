package edu.wpi.first.wpilibj2.command;

import java.util.HashSet;
import java.util.Set;

/**
 * A robot capability owned by exactly one subsystem; its {@link #periodic()}
 * runs every loop whether or not a command is active, and its default command
 * runs whenever no scheduled command requires it.
 */
public abstract class Subsystem {

    private Command defaultCommand = null;

    /** Registers this subsystem with the shared scheduler. */
    protected Subsystem() {
        CommandScheduler.getInstance().registerSubsystem(this);
    }

    public abstract void periodic();

    public Command getDefaultCommand() {
        return defaultCommand;
    }

    public void setDefaultCommand(Command command) {
        this.defaultCommand = command;
    }

    public String getName() {
        return getClass().getSimpleName();
    }

    /** Subsystems this one should never run in parallel with. */
    public Set<Subsystem> getRequirements() {
        return new HashSet<>();
    }
}
