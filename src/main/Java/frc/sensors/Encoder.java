package frc.sensors;

import frc.constants.RobotConstants;

/**
 * Quadrature encoder bound to one simulated motor; position/velocity are in
 * wheel radians, with helpers for meters and pulses.
 */
public class Encoder {

    private final frc.robot.Hardware.SimEncoder sim;

    public Encoder(String motorName) {
        this.sim = RobotConstants.PLANT.encoder(motorName);
    }

    /** Position in wheel radians since the last reset. */
    public double getPosition() {
        return sim.getPosition();
    }

    /** Velocity in wheel radians per second. */
    public double getVelocity() {
        return sim.getVelocity();
    }

    /** Linear distance travelled by the wheel (m). */
    public double getDistance() {
        return getPosition() * frc.constants.RobotConstants.WHEEL_RADIUS;
    }

    /** Distance expressed in encoder pulses. */
    public double getPulses() {
        return getPosition() * frc.constants.SensorConstants.ENCODER_CPR / (2.0 * Math.PI);
    }

    public void reset() {
        sim.reset();
    }
}
