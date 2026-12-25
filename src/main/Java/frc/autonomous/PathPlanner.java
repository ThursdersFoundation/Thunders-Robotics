package frc.autonomous;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Named waypoint paths used by {@link frc.commands.FollowPathCommand}.
 * Coordinates are field-frame meters; heading (optional) is radians.
 */
public final class PathPlanner {

    /** One stop along a path. */
    public static final class Waypoint {
        public final double x;
        public final double y;
        public final Double heading;   // null = keep current

        public Waypoint(double x, double y) {
            this(x, y, null);
        }

        public Waypoint(double x, double y, Double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    private static final Map<String, Waypoint[]> PATHS = new LinkedHashMap<>();

    static {
        PATHS.put("taxi", new Waypoint[]{
                new Waypoint(1.0, 0.0), new Waypoint(2.5, 0.0)});
        PATHS.put("score_run", new Waypoint[]{
                new Waypoint(1.0, 0.0), new Waypoint(2.0, 1.0), new Waypoint(3.5, 1.0)});
        PATHS.put("loop", new Waypoint[]{
                new Waypoint(1.0, 0.0), new Waypoint(1.0, 1.0),
                new Waypoint(0.0, 1.0), new Waypoint(0.0, 0.0)});
    }

    private PathPlanner() {
    }

    /** The waypoints of a named path (defensive copy). */
    public static Waypoint[] getPath(String name) {
        Waypoint[] w = PATHS.get(name);
        return w == null ? new Waypoint[0] : w.clone();
    }

    /** Registers or replaces a path at runtime. */
    public static void registerPath(String name, Waypoint... waypoints) {
        PATHS.put(name, waypoints.clone());
    }

    public static java.util.Set<String> pathNames() {
        return PATHS.keySet();
    }

    /** Total arc length of a path (m), waypoints joined by straight lines. */
    public static double length(Waypoint[] path) {
        double total = 0.0;
        for (int i = 1; i < path.length; i++) {
            total += Math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
        }
        return total;
    }
}
