package frc.commands;

import edu.wpi.first.wpilibj2.command.Command;

import frc.autonomous.PathPlanner;
import frc.subsystems.Drivetrain;

/**
 * Follows a named path from the {@link PathPlanner} library: pure-pursuit
 * style feedback (distance + heading errors) drives the omni base to each
 * waypoint in order, with a distance tolerance to advance.
 */
public class FollowPathCommand extends Command {

    private final Drivetrain drivetrain;
    private final PathPlanner.Waypoint[] path;
    private int index = 0;
    private final double toleranceM;
    private final double speedMps;
    private final double kp;

    public FollowPathCommand(Drivetrain drivetrain, String pathName) {
        super(drivetrain);
        this.drivetrain = drivetrain;
        this.path = PathPlanner.getPath(pathName);
        this.toleranceM = 0.15;
        this.speedMps = 1.0;
        this.kp = 1.2;
    }

    @Override
    public void initialize() {
        index = 0;
    }

    @Override
    public void execute() {
        if (index >= path.length) {
            return;
        }
        PathPlanner.Waypoint wp = path[index];
        double[] pose = drivetrain.getOdometryPose();
        double dx = wp.x - pose[0];
        double dy = wp.y - pose[1];
        double dist = Math.hypot(dx, dy);
        if (dist <= toleranceM) {
            index++;
            return;
        }
        // field-centric velocities proportional to the remaining error
        double vx = kp * dx / Math.max(dist, 1e-6) * Math.min(speedMps, kp * dist);
        double vy = kp * dy / Math.max(dist, 1e-6) * Math.min(speedMps, kp * dist);
        // face the waypoint while driving
        double desiredHeading = Math.atan2(dy, dx);
        double headingError = wrap(desiredHeading - pose[2]);
        drivetrain.driveMetersPerSec(vx, vy, clamp(2.0 * headingError, -1.5, 1.5));
    }

    @Override
    public boolean isFinished() {
        return index >= path.length;
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }

    private static double wrap(double a) {
        while (a > Math.PI) {
            a -= 2.0 * Math.PI;
        }
        while (a < -Math.PI) {
            a += 2.0 * Math.PI;
        }
        return a;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
