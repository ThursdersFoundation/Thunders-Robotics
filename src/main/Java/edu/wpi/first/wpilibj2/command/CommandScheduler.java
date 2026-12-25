package edu.wpi.first.wpilibj2.command;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.HashMap;
import java.util.Iterator;
import java.util.LinkedHashSet;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * The command-based scheduler: each loop it runs subsystem periodic methods,
 * initializes newly scheduled commands, executes active commands, respects
 * requirements (a new command preempts an active one that shares a
 * requirement) and finally starts default commands where nothing else is
 * running.
 */
public final class CommandScheduler {

    private static final CommandScheduler INSTANCE = new CommandScheduler();

    public static CommandScheduler getInstance() {
        return INSTANCE;
    }

    private final List<Subsystem> subsystems = new ArrayList<>();
    private final Map<Command, Set<Subsystem>> active = new LinkedHashMap<>();
    private final Map<Subsystem, Command> requiring = new HashMap<>();
    private final Map<Command, Double> elapsed = new HashMap<>();
    private double loopPeriod = 0.02;

    /** Advances one scheduler cycle. */
    public void run() {
        for (Subsystem s : subsystems) {
            s.periodic();
        }
        for (Iterator<Map.Entry<Command, Set<Subsystem>>> it = active.entrySet().iterator(); it.hasNext();) {
            Map.Entry<Command, Set<Subsystem>> entry = it.next();
            Command command = entry.getKey();
            double t = elapsed.get(command) + loopPeriod;
            elapsed.put(command, t);
            command.setElapsed(t);
            command.execute();
            if (command.isFinished() || command.timedOut()) {
                command.end(false);
                it.remove();
                elapsed.remove(command);
                for (Subsystem s : entry.getValue()) {
                    requiring.remove(s, command);
                }
            }
        }
        // default commands for idle subsystems
        for (Subsystem s : subsystems) {
            Command def = s.getDefaultCommand();
            if (def != null && !requiring.containsKey(s)) {
                schedule(def);
            }
        }
    }

    /** Schedules a command, preempting conflicting ones. */
    public boolean schedule(Command command) {
        if (active.containsKey(command)) {
            return false;
        }
        Set<Subsystem> required = command.getRequirements();
        if (required.isEmpty()) {
            return false;
        }
        for (Subsystem s : required) {
            Command conflict = requiring.get(s);
            if (conflict != null && conflict != command) {
                conflict.end(true);
                active.remove(conflict);
                elapsed.remove(conflict);
            }
        }
        active.put(command, new LinkedHashSet<>(required));
        elapsed.put(command, 0.0);
        for (Subsystem s : required) {
            requiring.put(s, command);
        }
        command.initialize();
        return true;
    }

    public void cancel(Command command) {
        if (active.containsKey(command)) {
            command.end(true);
            active.remove(command);
            elapsed.remove(command);
            for (Subsystem s : command.getRequirements()) {
                requiring.remove(s, command);
            }
        }
    }

    public boolean isScheduled(Command command) {
        return active.containsKey(command);
    }

    public void registerSubsystem(Subsystem subsystem) {
        if (!subsystems.contains(subsystem)) {
            subsystems.add(subsystem);
        }
    }

    public Collection<Command> getActiveCommands() {
        return Collections.unmodifiableCollection(active.keySet());
    }

    public boolean idle(Subsystem subsystem) {
        return !requiring.containsKey(subsystem);
    }

    public void setLoopPeriod(double seconds) {
        this.loopPeriod = seconds;
    }

    public void clearAll() {
        for (Command c : new ArrayList<>(active.keySet())) {
            cancel(c);
        }
        active.clear();
        elapsed.clear();
        requiring.clear();
    }
}
