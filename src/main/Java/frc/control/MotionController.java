package frc.control;

/**
 * Trajectory-shaped controller: a trapezoidal motion profile generator
 * followed by feed-forward + PID tracking (position loop with velocity and
 * acceleration feed-forward), as used by Talon SRX Motion Magic.
 */
public class MotionController {

    public static final class ProfileConstraints {
        public final double maxVelocity;
        public final double maxAcceleration;

        public ProfileConstraints(double maxVelocity, double maxAcceleration) {
            this.maxVelocity = maxVelocity;
            this.maxAcceleration = maxAcceleration;
        }
    }

    private final PIDController pid;
    private ProfileConstraints constraints;
    private double goal = 0.0;
    private double position = 0.0;
    private double velocity = 0.0;
    private double lastDt = 0.02;

    public MotionController(double kp, double kd, ProfileConstraints constraints) {
        this.pid = new PIDController(kp, 0.0, kd);
        this.constraints = constraints;
    }

    public void setGoal(double target) {
        this.goal = target;
    }

    public void setConstraints(ProfileConstraints constraints) {
        this.constraints = constraints;
    }

    public void reset(double position) {
        this.position = position;
        this.velocity = 0.0;
        pid.reset();
    }

    /** Advances the profile one dt and returns the motor output. */
    public double update(double currentPosition, double dt) {
        this.lastDt = dt;
        this.position = currentPosition;
        double distance = goal - position;
        if (Math.abs(distance) < 1e-4) {
            distance = 0.0;
            velocity = 0.0;   // snap to rest at the goal
        }
        double vMax = constraints.maxVelocity;
        double aMax = constraints.maxAcceleration;
        // velocity that can still be braked to zero within the distance
        double vStop = Math.sqrt(2.0 * aMax * Math.abs(distance));
        double vTarget = distance == 0.0
                ? 0.0
                : Math.signum(distance) * Math.min(vMax, vStop);
        velocity += clamp(vTarget - velocity, -aMax * dt, aMax * dt);
        // profile reference at the next step
        double refPos = position + velocity * dt;
        double refVel = velocity;
        double refAcc = clamp((vTarget - velocity) / dt, -aMax, aMax);
        pid.setSetpoint(refPos);
        double output = pid.update(currentPosition);
        output += 0.1 * refVel / vMax;         // velocity feed-forward
        output += 0.05 * refAcc / Math.max(aMax, 1e-9);  // accel feed-forward
        return clamp11(output);
    }

    public double getVelocity() {
        return velocity;
    }

    public double getGoal() {
        return goal;
    }

    public boolean atGoal(double tolerance) {
        return Math.abs(goal - position) <= tolerance && Math.abs(velocity) <= 0.05;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clamp11(double v) {
        return clamp(v, -1.0, 1.0);
    }
}
