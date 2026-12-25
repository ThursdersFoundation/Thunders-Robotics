package frc.robot;

/** Robot-wide state shared by commands, subsystems and the dashboard. */
public final class RobotState {

    /** Operational mode reported by the driver station. */
    public enum Mode {
        DISABLED, AUTONOMOUS, TELEOP, TEST
    }

    private static volatile Mode mode = Mode.DISABLED;
    private static volatile boolean emergencyStop = false;
    private static volatile double matchTimeSeconds = 0.0;
    private static volatile int allianceColor = 0;   // 0=red 1=blue (placeholder)
    private static volatile boolean autonomousDone = false;

    private RobotState() {
    }

    public static Mode getMode() {
        return mode;
    }

    public static void setMode(Mode newMode) {
        mode = newMode;
    }

    public static boolean inAutonomous() {
        return mode == Mode.AUTONOMOUS;
    }

    public static boolean inTeleop() {
        return mode == Mode.TELEOP;
    }

    public static boolean isEnabled() {
        return mode != Mode.DISABLED;
    }

    public static boolean isEmergencyStopped() {
        return emergencyStop;
    }

    public static void setEmergencyStop(boolean stopped) {
        emergencyStop = stopped;
    }

    public static double getMatchTime() {
        return matchTimeSeconds;
    }

    public static void setMatchTime(double seconds) {
        matchTimeSeconds = seconds;
    }

    public static boolean isAutonomousDone() {
        return autonomousDone;
    }

    public static void setAutonomousDone(boolean done) {
        autonomousDone = done;
    }

    /** Reset transient flags (called when the robot is disabled). */
    public static void reset() {
        emergencyStop = false;
        autonomousDone = false;
        matchTimeSeconds = 0.0;
    }
}
