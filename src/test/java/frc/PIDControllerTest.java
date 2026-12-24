package frc;

import frc.control.PIDController;
import frc.control.MotionController;
import frc.tests.Assertions;

/** PID and motion-profile controller tests. */
public class PIDControllerTest {

    public static void main(String[] args) {
        Assertions.reset();

        // proportional-only loop on a pure integrator plant: error -> 0
        PIDController pid = new PIDController(0.5, 0.0, 0.0);
        pid.setSetpoint(1.0);
        double measurement = 0.0;
        for (int i = 0; i < 600; i++) {
            measurement += 0.02 * pid.update(measurement);
        }
        Assertions.check(Math.abs(pid.getError()) < 0.05,
                "P loop reduces error, err=" + pid.getError());

        // PI removes steady-state error as well
        PIDController pi = new PIDController(0.5, 0.8, 0.0);
        pi.setSetpoint(1.0);
        measurement = 0.0;
        for (int i = 0; i < 800; i++) {
            measurement += 0.02 * pi.update(measurement);
        }
        Assertions.check(Math.abs(pi.getError()) < 0.05,
                "PI removes offset, err=" + pi.getError());

        // output clamps to [-1, 1]
        PIDController raw = new PIDController(100.0, 0.0, 0.0);
        raw.setSetpoint(5.0);
        Assertions.check(raw.update(0.0) <= 1.0, "output clamped high");
        raw.setSetpoint(-5.0);
        raw.reset();
        Assertions.check(raw.update(0.0) >= -1.0, "output clamped low");

        // motion controller reaches the goal and stops
        MotionController motion = new MotionController(2.0, 0.05,
                new MotionController.ProfileConstraints(1.0, 2.0));
        motion.reset(0.0);
        motion.setGoal(0.8);
        double position = 0.0;
        for (int i = 0; i < 600 && !motion.atGoal(0.02); i++) {
            position += 0.02 * motion.update(position, 0.02);  // integrator plant
        }
        Assertions.check(motion.atGoal(0.02), "motion reaches goal, pos=" + position);

        Assertions.report("PIDControllerTest");
    }
}
