package frc.robot;

import java.util.LinkedHashMap;
import java.util.Map;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;

import frc.commands.ArmCommand;
import frc.commands.DriveCommand;
import frc.commands.EmergencyStopCommand;
import frc.commands.IntakeCommand;
import frc.subsystems.Arm;
import frc.subsystems.Drivetrain;
import frc.subsystems.Elevator;
import frc.subsystems.Intake;
import frc.subsystems.Sensors;
import frc.subsystems.Shooter;
import frc.subsystems.Vision;

/**
 * Wires the robot: constructs subsystems, binds default commands and the
 * teleop controls, and selects the autonomous routine. Virtual joysticks are
 * plain double suppliers so the whole container is testable headless.
 */
public class RobotContainer {

    // Subsystems (singletons for the lifetime of the program)
    private final Drivetrain drivetrain = new Drivetrain();
    private final Arm arm = new Arm();
    private final Elevator elevator = new Elevator();
    private final Intake intake = new Intake();
    private final Shooter shooter = new Shooter();
    private final Vision vision = new Vision();
    private final Sensors sensors = new Sensors();

    // Virtual joystick axes (set from the driver station / tests)
    private volatile double driverX, driverY, driverOmega;

    // Autonomous selection
    private String selectedAuto = "taxi";

    private final Map<String, Command> bindings = new LinkedHashMap<>();

    public RobotContainer() {
        configureDefaults();
        configureBindings();
    }

    private void configureDefaults() {
        drivetrain.setDefaultCommand(new RunCommand(
                () -> drivetrain.driveMetersPerSec(driverX, driverY, driverOmega),
                drivetrain));
    }

    private void configureBindings() {
        bindings.put("score", new IntakeCommand(intake, true).withTimeout(1.0));
        bindings.put("arm_home", new ArmCommand(arm, ArmCommand.home()));
        bindings.put("arm_extended", new ArmCommand(arm, ArmCommand.extended()));
        bindings.put("elevator_high", new ArmCommand(arm, elevator, 45.0, 1.0));
        bindings.put("e_stop", new EmergencyStopCommand(drivetrain, arm, elevator,
                intake, shooter));
        bindings.put("intake", new IntakeCommand(intake));
        bindings.put("outtake", new IntakeCommand(intake, true));
    }

    public Command binding(String name) {
        return bindings.get(name);
    }

    public Map<String, Command> getBindings() {
        return bindings;
    }

    // --- virtual driver station -------------------------------------------

    public void setDriverInput(double x, double y, double omega) {
        this.driverX = x;
        this.driverY = y;
        this.driverOmega = omega;
    }

    public void setSelectedAuto(String name) {
        this.selectedAuto = name;
    }

    public String getSelectedAuto() {
        return selectedAuto;
    }

    // --- accessors used by Robot / tests ----------------------------------

    public Drivetrain drivetrain() {
        return drivetrain;
    }

    public Arm arm() {
        return arm;
    }

    public Elevator elevator() {
        return elevator;
    }

    public Intake intake() {
        return intake;
    }

    public Shooter shooter() {
        return shooter;
    }

    public Vision vision() {
        return vision;
    }

    public Sensors sensors() {
        return sensors;
    }

    /** Number of live subsystems (dashboard metric). */
    public static int subsystemCount() {
        return 7;
    }

    /** Standard teleop drive command bound to the virtual axes. */
    public DriveCommand teleopDriveCommand() {
        return new DriveCommand(drivetrain, () -> driverX, () -> driverY, () -> driverOmega);
    }
}
