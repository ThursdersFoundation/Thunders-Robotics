package frc;

import edu.wpi.first.wpilibj.RobotBase;

import frc.robot.Robot;

/**
 * Entry point of the Thunders robot program (FRC-style).
 *
 * <p>Launches {@link Robot}, which wires the scheduler, subsystems and
 * hardware backend. The real robot runs on roboRIO; in this repository the
 * program also boots on the desktop because the framework is self-contained.
 */
public final class Main {

    private Main() {
    }

    public static void main(String[] args) {
        RobotBase.startRobot(Robot::new);
    }
}
