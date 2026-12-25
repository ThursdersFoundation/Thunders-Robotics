package edu.wpi.first.wpilibj;

import java.util.ArrayList;
import java.util.List;

/**
 * Timed robot loop shim: dispatches mode and periodic callbacks at a fixed
 * period. On the desktop the clock is wall time unless a simulation clock is
 * injected by tests.
 */
public abstract class TimedRobot extends RobotBase {

    public static final double kDefaultPeriod = 0.02;   // 50 Hz

    private final double periodSeconds;
    private final List<Runnable> periodics = new ArrayList<>();
    private boolean running = true;

    protected TimedRobot() {
        this(kDefaultPeriod);
    }

    protected TimedRobot(double periodSeconds) {
        this.periodSeconds = periodSeconds;
    }

    public void addPeriodic(Runnable callback) {
        periodics.add(callback);
    }

    public double getPeriod() {
        return periodSeconds;
    }

    /** Runs the robot loop; override to change shutdown semantics. */
    public void startCompetition() {
        robotInit();
        long periodMs = (long) (periodSeconds * 1000.0);
        while (running) {
            loopOnce();
            try {
                Thread.sleep(periodMs);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }
        endCompetition();
    }

    /** Executes a single cycle of the loop (used by tests). */
    public void loopOnce() {
        boolean enabled = DriverStation.enabled;
        boolean autonomous = DriverStation.autonomous;
        Mode prev = currentMode;
        Mode next = modeOf(enabled, autonomous);
        if (next != prev) {
            switchMode(prev, next);
        }
        currentMode = next;
        switch (next) {
            case DISABLED -> disabledPeriodic();
            case AUTONOMOUS -> autonomousPeriodic();
            case TELEOP -> teleopPeriodic();
            case TEST -> testPeriodic();
        }
        robotPeriodic();
        for (Runnable r : periodics) {
            r.run();
        }
    }

    public void endCompetition() {
        running = false;
    }

    /** Modes of the timed robot loop. */
    public enum Mode { DISABLED, AUTONOMOUS, TELEOP, TEST }

    private Mode currentMode = Mode.DISABLED;

    private Mode modeOf(boolean enabled, boolean autonomous) {
        if (!enabled) {
            return Mode.DISABLED;
        }
        if (autonomous) {
            return Mode.AUTONOMOUS;
        }
        if (DriverStation.test) {
            return Mode.TEST;
        }
        return Mode.TELEOP;
    }

    private void switchMode(Mode prev, Mode next) {
        switch (next) {
            case DISABLED -> disabledExit();
            case AUTONOMOUS -> {
                if (prev == Mode.DISABLED) {
                    autonomousInit();
                } else {
                    autonomousExit();
                }
            }
            case TELEOP -> teleopInit();
            case TEST -> testInit();
            default -> { }
        }
    }

    // Lifecycle hooks (override as needed)
    public void robotInit() { }
    public void robotPeriodic() { }
    public void disabledPeriodic() { }
    public void disabledExit() { }
    public void autonomousInit() { }
    public void autonomousPeriodic() { }
    public void autonomousExit() { }
    public void teleopInit() { }
    public void teleopPeriodic() { }
    public void teleopExit() { }
    public void testInit() { }
    public void testPeriodic() { }
    public void testExit() { }
    public void simulationPeriodic() { }
}
