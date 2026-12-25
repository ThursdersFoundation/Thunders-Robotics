package frc.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;

import frc.subsystems.Drivetrain;

/**
 * Teleop drive: translates joystick-style suppliers into field-centric
 * omni velocities every cycle. Stops when the robot is e-stopped.
 */
public class DriveCommand extends Command {

    private final Drivetrain drivetrain;
    private final DoubleSupplier xSupplier;
    private final DoubleSupplier ySupplier;
    private final DoubleSupplier omegaSupplier;

    public DriveCommand(Drivetrain drivetrain,
                        DoubleSupplier x, DoubleSupplier y, DoubleSupplier omega) {
        super(drivetrain);
        this.drivetrain = drivetrain;
        this.xSupplier = x;
        this.ySupplier = y;
        this.omegaSupplier = omega;
    }

    @Override
    public void initialize() {
        drivetrain.stop();
    }

    @Override
    public void execute() {
        if (frc.robot.RobotState.isEmergencyStopped()) {
            drivetrain.stop();
            return;
        }
        drivetrain.driveMetersPerSec(xSupplier.getAsDouble(),
                                    ySupplier.getAsDouble(),
                                    omegaSupplier.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
    }

    @Override
    public String getName() {
        return "DriveCommand";
    }
}
