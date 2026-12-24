package frc;

import frc.robot.Robot;
import frc.robot.RobotState;
import frc.tests.Assertions;

/** Headless robot boot + autonomous smoke test. */
public class RobotTest {

    public static void main(String[] args) {
        Assertions.reset();
        Robot robot = Robot.boot();

        // boot state: disabled, no e-stop
        Assertions.check(!RobotState.isEnabled(), "boots disabled");
        Assertions.check(!RobotState.isEmergencyStopped(), "no e-stop at boot");

        // run the default taxi routine through the autonomous period
        edu.wpi.first.wpilibj.RobotBase.DriverStation.enabled = true;
        edu.wpi.first.wpilibj.RobotBase.DriverStation.autonomous = true;
        robot.autonomousInit();
        for (int i = 0; i < 400 && !RobotState.isAutonomousDone(); i++) {
            robot.loopOnce();
        }
        Assertions.check(RobotState.isAutonomousDone(), "taxi routine completes");

        // robot moved off the start line (>= 1 m along +x)
        double[] pose = robot.getContainer().drivetrain().getOdometryPose();
        Assertions.check(pose[0] > 1.0, "robot travels past 1 m, x=" + pose[0]);

        // teleop: axes flow through the default drive command
        robot.disabledInit();
        edu.wpi.first.wpilibj.RobotBase.DriverStation.autonomous = false;
        robot.teleopInit();
        robot.getContainer().setDriverInput(0.5, 0.0, 0.0);
        for (int i = 0; i < 50; i++) {
            robot.loopOnce();
        }
        Assertions.check(robot.getContainer().drivetrain().getVx() > 0.05,
                "teleop drives forward, vx=" + robot.getContainer().drivetrain().getVx());

        Assertions.report("RobotTest");
    }
}
