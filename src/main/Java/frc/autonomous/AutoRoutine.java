package frc.autonomous;

import java.util.LinkedHashMap;
import java.util.Map;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;

import frc.commands.ArmCommand;
import frc.commands.FollowPathCommand;
import frc.commands.IntakeCommand;
import frc.commands.DriveCommand;
import frc.subsystems.Drivetrain;
import frc.subsystems.Intake;
import frc.subsystems.Shooter;

/**
 * A named autonomous routine: builds the command sequence it runs. The
 * library holds the standard choices selectable from the dashboard.
 */
public class AutoRoutine {

    private final String name;
    private final java.util.function.BiFunction<Drivetrain, Intake, Command> builder;

    public interface Builder {
        Command build(Drivetrain drivetrain, Intake intake, Shooter shooter);
    }

    public AutoRoutine(String name, Builder builder) {
        this.name = name;
        this.builder = (d, i) -> builder.build(d, i, null);
    }

    public String getName() {
        return name;
    }

    /** Builds the concrete command sequence for this routine. */
    public Command build(Drivetrain drivetrain, Intake intake, Shooter shooter) {
        return builder.apply(drivetrain, intake);
    }

    private static final Map<String, AutoRoutine> LIBRARY = buildLibrary();

    private static Map<String, AutoRoutine> buildLibrary() {
        Map<String, AutoRoutine> m = new LinkedHashMap<>();
        m.put("score_taxi", new AutoRoutine("score_taxi", (d, i, s) -> new SequentialCommandGroup(
                new IntakeCommand(i, true).withTimeout(1.0),
                new FollowPathCommand(d, "taxi"))));
        m.put("taxi", taxi());
        m.put("score_only", new AutoRoutine("score_only", (d, i, s) ->
                new IntakeCommand(i, true).withTimeout(1.0)));
        return m;
    }

    /** Simple routine: drive off the starting line and stop. */
    public static AutoRoutine taxi() {
        return new AutoRoutine("taxi", (d, i, s) -> new FollowPathCommand(d, "taxi"));
    }

    public static Map<String, AutoRoutine> library() {
        return LIBRARY;
    }

    public static AutoRoutine byName(String name) {
        return LIBRARY.getOrDefault(name, taxi());
    }
}
