package edu.wpi.first.wpilibj2.command;

/** Ends as soon as {@link #m_condition} becomes true. */
public class WaitUntilCommand extends Command {

    private final java.util.function.BooleanSupplier condition;

    public WaitUntilCommand(java.util.function.BooleanSupplier condition) {
        this.condition = condition;
    }

    @Override
    public boolean isFinished() {
        return condition.getAsBoolean();
    }

    @Override
    public String getName() {
        return "WaitUntilCommand";
    }
}
