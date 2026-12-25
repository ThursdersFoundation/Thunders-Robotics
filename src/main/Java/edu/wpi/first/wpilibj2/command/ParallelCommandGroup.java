package edu.wpi.first.wpilibj2.command;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Set;
import java.util.stream.Collectors;

/**
 * Runs commands concurrently; the group ends when all have ended (unlike
 * {@link ParallelRaceGroup}, which ends as soon as any member finishes).
 */
public class ParallelCommandGroup extends Command {

    private final List<Command> commands;
    private final boolean[] finished;

    public ParallelCommandGroup(Command... commands) {
        this.commands = new ArrayList<>(Arrays.asList(commands));
        this.finished = new boolean[commands.length];
    }

    @Override
    public Set<Subsystem> getRequirements() {
        return commands.stream()
                .flatMap(c -> c.getRequirements().stream())
                .collect(Collectors.toSet());
    }

    @Override
    public void initialize() {
        for (int i = 0; i < commands.size(); i++) {
            finished[i] = false;
            commands.get(i).initialize();
        }
    }

    @Override
    public void execute() {
        for (int i = 0; i < commands.size(); i++) {
            if (finished[i]) {
                continue;
            }
            Command c = commands.get(i);
            c.execute();
            if (c.isFinished()) {
                c.end(false);
                finished[i] = true;
            }
        }
    }

    @Override
    public boolean isFinished() {
        for (boolean f : finished) {
            if (!f) {
                return false;
            }
        }
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        for (int i = 0; i < commands.size(); i++) {
            if (!finished[i]) {
                commands.get(i).end(true);
                finished[i] = true;
            }
        }
    }
}
