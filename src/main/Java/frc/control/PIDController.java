package frc.control;

/**
 * Classic discrete PID with i-zone, derivative low-pass and output clamp.
 * Anti-windup: the integrator freezes when the output saturates and the
 * error pushes further into the saturation.
 */
public class PIDController {

    private double kp, ki, kd;
    private final double period;

    private double setpoint = 0.0;
    private double measurement = 0.0;
    private double integral = 0.0;
    private double lastError = Double.NaN;
    private double derivFilter = 0.0;
    private double output = 0.0;
    private final double iZone;
    private final double minOutput;
    private final double maxOutput;

    public PIDController(double kp, double ki, double kd) {
        this(kp, ki, kd, 0.02);
    }

    public PIDController(double kp, double ki, double kd, double period) {
        this(kp, ki, kd, period, 1.0e-4, -1.0, 1.0);
    }

    public PIDController(double kp, double ki, double kd, double period,
                         double iZone, double minOutput, double maxOutput) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.period = period;
        this.iZone = iZone;
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
    }

    public double update(double measurement) {
        this.measurement = measurement;
        double error = setpoint - measurement;
        if (Math.abs(error) <= iZone) {
            integral += error * period;
        }
        if (Double.isNaN(lastError)) {
            lastError = error;
        }
        double deriv = (error - lastError) / period;
        derivFilter = 0.8 * derivFilter + 0.2 * deriv;   // 1st-order low-pass
        lastError = error;
        double raw = kp * error + ki * integral + kd * derivFilter;
        output = clamp(raw);
        // anti-windup: undo the integration step if it deepened saturation
        if (raw != output && Math.signum(error) == Math.signum(raw)) {
            integral -= error * period;
        }
        return output;
    }

    public void setSetpoint(double value) {
        this.setpoint = value;
        this.lastError = Double.NaN;   // no derivative kick on setpoint change
    }

    public double getSetpoint() {
        return setpoint;
    }

    public double getError() {
        return setpoint - measurement;
    }

    public void reset() {
        integral = 0.0;
        lastError = Double.NaN;
        derivFilter = 0.0;
        output = 0.0;
    }

    public void setGains(double kp, double ki, double kd) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
    }

    public double getOutput() {
        return output;
    }

    public boolean atSetpoint(double tolerance) {
        return Math.abs(getError()) <= tolerance;
    }

    private double clamp(double v) {
        return Math.max(minOutput, Math.min(maxOutput, v));
    }
}
