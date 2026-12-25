package edu.wpi.first.wpilibj;

import java.util.function.Supplier;

/**
 * Base class for robot programs (desktop-runnable shim of the WPILib API).
 *
 * <p>Boots the robot and services the main loop until killed. On a roboRIO
 * this is the FRC program entry; on the desktop the loop is driven by wall
 * time and the virtual driver station below.
 */
public abstract class RobotBase {

    /** Virtual driver station state shared with the shim controllers. */
    public static final class DriverStation {
        public static volatile boolean enabled = false;
        public static volatile boolean autonomous = false;
        public static volatile boolean teleop = false;
        public static volatile boolean test = false;
        /** Simulated time (s) advanced by the robot loop; -1 when using wall clock. */
        public static volatile double simTime = -1.0;
    }

    protected RobotBase() {
    }

    /** Runs the robot loop until endCompetition; implemented by TimedRobot. */
    public abstract void startCompetition();

    public static <R extends RobotBase> void startRobot(java.util.function.Supplier<R> robotSupplier) {
        R robot = robotSupplier.get();
        robot.startCompetition();
    }

    /** True when the program runs on the desktop instead of a roboRIO. */
    public static boolean isSimulation() {
        return true;
    }
}
