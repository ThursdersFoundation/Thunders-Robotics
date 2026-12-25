package edu.wpi.first.wpilibj2.command;

/** Repeats a command forever (the standard "default command" body). */
public class RunCommand extends Command {

    private final Runnable body;

    public RunCommand(Runnable body, Subsystem... requirements) {
        super(requirements);
        this.body = body;
    }

    @Override
    public void execute() {
        body.run();
    }

    @Override
    public String getName() {
        return "RunCommand";
    }
}
