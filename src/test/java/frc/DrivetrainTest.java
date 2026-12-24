package frc;

import frc.subsystems.Drivetrain;
import frc.tests.Assertions;

/** Drivetrain kinematics, odometry and saturation tests. */
public class DrivetrainTest {

    public static void main(String[] args) {
        Assertions.reset();
        Drivetrain drive = new Drivetrain();

        // forward-only command produces +x body velocity in the plant
        drive.driveMetersPerSec(1.0, 0.0, 0.0);
        double[] out = drive.getWheelOutputs();
        Assertions.check(out[0] > 0 && out[1] > 0 && out[2] > 0 && out[3] > 0,
                "forward command spins all wheels forward");
        Assertions.checkEquals(out[0], out[1], 1e-9, "FL and FR match for pure x");
        Assertions.checkEquals(out[0], out[2], 1e-9, "FL and BL match for pure x");

        // rotate-in-place: wheels on each side oppose
        drive.driveMetersPerSec(0.0, 0.0, 1.0);
        out = drive.getWheelOutputs();
        Assertions.check(out[0] > 0 && out[1] < 0, "spin: FL +, FR -");

        // diagonal (vy) uses the mirrored pair mix
        drive.driveMetersPerSec(0.0, 0.5, 0.0);
        out = drive.getWheelOutputs();
        Assertions.checkEquals(out[0], -out[1], 1e-9, "vy mirrors FL/FR");

        // saturation: huge command still within [-1, 1]
        drive.driveMetersPerSec(100.0, 100.0, 100.0);
        out = drive.getWheelOutputs();
        for (int i = 0; i < 4; i++) {
            Assertions.check(Math.abs(out[i]) <= 1.0 + 1e-9, "wheel " + i + " saturated");
        }

        // odometry integrates a straight run (plant runs 5 s at 0.5 m/s;
        // motor time constant 0.15 s means ~1.9 m is reached after 5 s)
        Drivetrain drive2 = new Drivetrain();
        drive2.resetOdometry();
        var plant = frc.constants.RobotConstants.PLANT;
        drive2.driveMetersPerSec(0.5, 0.0, 0.0);
        for (int i = 0; i < 250; i++) {           // 5 s at 50 Hz
            plant.update(0.02);
            drive2.periodic();
        }
        double[] pose = drive2.getOdometryPose();
        Assertions.check(Math.abs(pose[0] - 1.9) < 0.35,
                "odometry x ~ 1.9 m after 5 s at 0.5 m/s, got " + pose[0]);
        Assertions.check(Math.abs(pose[1]) < 0.05, "odometry y stays ~0");

        Assertions.report("DrivetrainTest");
    }
}
