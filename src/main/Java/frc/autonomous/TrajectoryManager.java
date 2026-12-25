package frc.autonomous;

import java.util.ArrayList;
import java.util.List;

/**
 * Builds and caches time-parameterized trajectories: constant-speed sampling
 * of a polyline with per-sample position, heading and velocity. Consumers
 * (e.g. a trajectory-tracking command) index samples by elapsed time.
 */
public final class TrajectoryManager {

    /** One sample of the trajectory at a given time. */
    public static final class Sample {
        public final double time;       // s
        public final double x, y;       // m
        public final double heading;    // rad
        public final double velocity;   // m/s

        Sample(double time, double x, double y, double heading, double velocity) {
            this.time = time;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.velocity = velocity;
        }
    }

    private TrajectoryManager() {
    }

    /**
     * Samples a polyline at constant velocity with the given period.
     *
     * @param path     waypoints to follow
     * @param velocity constant speed (m/s), must be positive
     * @param period   sample period (s)
     */
    public static List<Sample> sampleConstantVelocity(PathPlanner.Waypoint[] path,
                                                      double velocity, double period) {
        List<Sample> out = new ArrayList<>();
        if (path.length == 0 || velocity <= 0) {
            return out;
        }
        double t = 0.0;
        out.add(new Sample(0.0, path[0].x, path[0].y,
                path[0].heading == null ? 0.0 : path[0].heading, velocity));
        for (int i = 1; i < path.length; i++) {
            double dx = path[i].x - path[i - 1].x;
            double dy = path[i].y - path[i - 1].y;
            double segLen = Math.hypot(dx, dy);
            if (segLen < 1e-9) {
                continue;
            }
            double heading = path[i].heading == null
                    ? Math.atan2(dy, dx)
                    : path[i].heading;
            double steps = Math.max(1, Math.ceil(segLen / (velocity * period)));
            for (int s = 1; s <= steps; s++) {
                double frac = s / steps;
                t += period;
                out.add(new Sample(t,
                        path[i - 1].x + dx * frac,
                        path[i - 1].y + dy * frac,
                        heading, velocity));
            }
        }
        return out;
    }

    /** Total duration of a constant-velocity run over a path (s). */
    public static double duration(PathPlanner.Waypoint[] path, double velocity) {
        return PathPlanner.length(path) / velocity;
    }
}
