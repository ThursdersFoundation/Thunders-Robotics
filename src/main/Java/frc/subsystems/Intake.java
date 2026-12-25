package frc.subsystems;

import edu.wpi.first.wpilibj.MotorController;
import edu.wpi.first.wpilibj2.command.Subsystem;

import frc.constants.MotorConstants;
import frc.constants.RobotConstants;
import frc.robot.Hardware;

/**
 * Game-piece intake: two rollers plus a beam-break sensor that detects a
 * captured piece.
 */
public class Intake extends Subsystem {

    private final MotorController left = new MotorController(MotorConstants.INTAKE_LEFT);
    private final MotorController right = new MotorController(MotorConstants.INTAKE_RIGHT);
    private final Hardware plant = RobotConstants.PLANT;

    /** Rolls in (positive) or out (negative), stopped at 0. */
    public void run(double speed) {
        double v = clampAbs(speed * MotorConstants.INTAKE_SPEED);
        left.set(v);
        right.set(-v);   // mirrored roller
        plant.motor(MotorConstants.INTAKE_LEFT).output = left.get();
        plant.motor(MotorConstants.INTAKE_RIGHT).output = right.get();
    }

    public void stop() {
        left.stopMotor();
        right.stopMotor();
        plant.motor(MotorConstants.INTAKE_LEFT).output = 0.0;
        plant.motor(MotorConstants.INTAKE_RIGHT).output = 0.0;
    }

    /** True while a game piece sits on the beam-break sensor. */
    public boolean hasPiece() {
        return plant.intakeBeamBreak;
    }

    @Override
    public void periodic() {
        if (hasPiece() && Math.abs(left.get()) > 0.0) {
            // hold the piece gently once captured
            left.set(0.1);
            right.set(-0.1);
            plant.motor(MotorConstants.INTAKE_LEFT).output = 0.1;
            plant.motor(MotorConstants.INTAKE_RIGHT).output = -0.1;
        }
    }

    private static double clampAbs(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }
}
