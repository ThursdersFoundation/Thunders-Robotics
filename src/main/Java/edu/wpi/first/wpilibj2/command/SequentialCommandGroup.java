package edu.wpi.first.wpilibj2.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;
import java.util.stream.Stream;

/** Runs commands one after another; the group ends when the last ends. */
public class SequentialCommandGroup extends Command {

    private final List<Command> commands;
    private int index = 0;

    public SequentialCommandGroup(Command... commands) {
        this.commands = new ArrayList<>(Arrays.asList(commands));
    }

    public SequentialCommandGroup(List<Command> commands) {
        this.commands = new ArrayList<>(commands);
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return commands.stream()
                .flatMap(c -> c.getRequirements().stream())
                .collect(Collectors.toSet());
    }

    @Override
    public String getName() {
        return "Sequential[" + commands.size() + "]";
    }

    @Override
    public void initialize() {
        index = 0;
        if (!commands.isEmpty()) {
            commands.get(0).initialize();
        }
    }

    @Override
    public void execute() {
        while (index < commands.size()) {
            Command current = commands.get(index);
            current.execute();
            if (!current.isFinished()) {
                return;
            }
            current.end(false);
            index++;
            if (index < commands.size()) {
                commands.get(index).initialize();
            }
        }
    }

    @Override
    public boolean isFinished() {
        return index >= commands.size();
    }

    @Override
    public void end(boolean interrupted) {
        if (interrupted && index < commands.size()) {
            commands.get(index).end(true);
        }
    }
}
