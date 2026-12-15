package first.team1512.robot.drive;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Voltage;
import org.wpilib.util.Alert;

import com.ctre.phoenix6.SignalLogger;

public class DriveTuningCommands {
    private final Drivetrain drivetrain;

    private final SysIdCommands steerRun;
    private final SysIdCommands linearRun;
    private final SysIdCommands rotationRun;

    private final String logDirectory = "/home/systemcore/logs";

    private final Alert wheelReporter;

    private final ChassisVelocities slowForward = new ChassisVelocities(0.3, 0.0, 0.0);
    private final ChassisVelocities slowRotateCCW = new ChassisVelocities(0.0, 0.0, 1.0);

    public DriveTuningCommands(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;

        SysIdRoutine steerRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(1),
                Volts.of(2.5),
                Seconds.of(10),
                state -> SignalLogger.writeString("State", state.toString())
            ), 
            new SysIdRoutine.Mechanism(
                ((Voltage volts) -> drivetrain.runSteerSysId(volts.in(Volts))),
                null, drivetrain)
        );
        SysIdRoutine linearRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(2), // it's actually amps.
                Volts.of(20),
                Seconds.of(6),
                state -> SignalLogger.writeString("State", state.toString())
            ), 
            new SysIdRoutine.Mechanism(
                ((Voltage volts) -> drivetrain.runLinearSysId(volts.in(Volts))),
                null, drivetrain)
        );
        SysIdRoutine rotationRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.per(Second).of(1.5), // same here, its amps.
                Volts.of(15),
                Seconds.of(5),
                state -> SignalLogger.writeString("State", state.toString())
            ), 
            new SysIdRoutine.Mechanism(((Voltage volts) -> drivetrain.runRotationSysId(volts.in(Volts))),
            null, drivetrain)
        );

        steerRun = new SysIdCommands(
            () -> steerRoutine.quasistatic(Direction.FORWARD),
            () -> steerRoutine.quasistatic(Direction.REVERSE),
            () -> steerRoutine.dynamic(Direction.FORWARD),
            () -> steerRoutine.dynamic(Direction.REVERSE)
        );

        linearRun = new SysIdCommands(
            () -> linearSysIdGuarded(() -> linearRoutine.quasistatic(Direction.FORWARD)),
            () -> linearSysIdGuarded(() -> linearRoutine.quasistatic(Direction.REVERSE)),
            () -> linearSysIdGuarded(() -> linearRoutine.dynamic(Direction.FORWARD)),
            () -> linearSysIdGuarded(() -> linearRoutine.dynamic(Direction.REVERSE))
        );

        rotationRun = new SysIdCommands(
            () -> rotationRoutine.quasistatic(Direction.FORWARD),
            () -> rotationRoutine.quasistatic(Direction.REVERSE),
            () -> rotationRoutine.dynamic(Direction.FORWARD),
            () -> rotationRoutine.dynamic(Direction.REVERSE)
        );

        wheelReporter = new Alert("Tuning", "wheelDiameter", "Wheel Diameter: " + DrivePreferences.getWheelDiameterMeters() + "m or " + (DrivePreferences.getWheelDiameterMeters() * 39.3700787402) + "in", Alert.Level.LOW);
        wheelReporter.set(true);
    }

    public Command runSteerSysId() {
        return Commands.sequence(
            drivetrain.run(() -> drivetrain.driveAutomatedRobot(slowForward))
                .withTimeout(1.0)
                .andThen(() -> drivetrain.driveAutomatedRobot(new ChassisVelocities()))
                .andThen(Commands.waitSeconds(0.5)),
            steerRun.fullRun(1.5, logDirectory + "/sysid/drive-steer")
        );
    }

    public Command runLinearSysId() {
        return Commands.sequence(
            drivetrain.run(() -> drivetrain.driveAutomatedRobot(slowForward))
                .withTimeout(1.0)
                .andThen(() -> drivetrain.driveAutomatedRobot(new ChassisVelocities()))
                .andThen(Commands.waitSeconds(0.5)),
            linearRun.fullRun(1.5, logDirectory + "/sysid/drive-linear")
        );
    }

    public Command runRotationSysId() {
        return Commands.sequence(
            drivetrain.run(() -> drivetrain.driveAutomatedRobot(slowRotateCCW))
                .withTimeout(1.0)
                .andThen(() -> drivetrain.driveAutomatedRobot(new ChassisVelocities()))
                .andThen(Commands.waitSeconds(0.5)),
            rotationRun.fullRun(1.5, logDirectory + "/sysid/drive-rotation")
        );
    }

    public Command tuneWheelDiameter() {
        double[] start = new double[5]; // 1 yaw, 4 drive wheel positions
        double[] end = new double[5];
        return Commands.deadline(
            Commands.sequence(
                Commands.waitSeconds(1.5),
                Commands.runOnce(() -> {
                    start[0] = drivetrain.getUnwrappedGyroHeading().in(Radians);
                    double[] rad = Arrays.stream(drivetrain.getModuleDrivePositions()).mapToDouble(a -> a.in(Radians)).toArray();
                    System.arraycopy(rad, 0, start, 1, 4);
                }),
                Commands.waitSeconds(20),
                Commands.runOnce(() -> {
                    end[0] = drivetrain.getUnwrappedGyroHeading().in(Radians);
                    double[] rad = Arrays.stream(drivetrain.getModuleDrivePositions()).mapToDouble(a -> a.in(Radians)).toArray();
                    System.arraycopy(rad, 0, end, 1, 4);
                })
            ),
            drivetrain.run(() -> drivetrain.driveAutomatedField(slowRotateCCW))
        ).andThen(() -> drivetrain.driveManualField(new ChassisVelocities()))
        .finallyDo(interrupted -> {
            if (interrupted) return;

            double sum = 0;
            for (int i = 1; i < 5; ++i) {
                sum += Math.abs(end[i] - start[i]);
            }
            double moduleDistance = Math.sqrt(Math.pow(DriveConstants.Module.FB_LENGTH / 2, 2) + Math.pow(DriveConstants.Module.LR_LENGTH / 2, 2));
            double wheelDiameter = 2 * moduleDistance * Math.abs(end[0] - start[0]) / (sum / 4);
            double wheelDiameterInches = wheelDiameter * 39.3700787402; // stupid inches
            DriverStationErrors.reportWarning("Wheel Diameter: " + wheelDiameter + "m or " + wheelDiameterInches + "in", false);
            wheelReporter.setText("Wheel Diameter: " + wheelDiameter + "m or " + wheelDiameterInches + "in");
            DrivePreferences.setNewWheelDiameterMeters(wheelDiameter);
        });
    }

    private Command linearSysIdGuarded(Supplier<Command> test) {
        return test.get().until(() -> drivetrain.getFieldRelativeVelocity().getNorm() > 3.0);
    }

    record SysIdCommands(
        Supplier<Command> quasistaticForward,
        Supplier<Command> quasistaticReverse,
        Supplier<Command> dynamicForward,
        Supplier<Command> dynamicReverse) {
            Command fullRun(double intervalSeconds, String directory) {
                return Commands.sequence(
                    Commands.runOnce(() -> {
                        try { Files.createDirectories(Path.of(directory)); } catch (IOException e) { e.printStackTrace(); }
                        SignalLogger.setPath(directory);
                    }),
                    quasistaticForward.get(),
                    Commands.waitSeconds(intervalSeconds),
                    quasistaticReverse.get(),
                    Commands.waitSeconds(intervalSeconds),
                    dynamicForward.get(),
                    Commands.waitSeconds(intervalSeconds),
                    dynamicReverse.get()
                ).finallyDo(() -> SignalLogger.setPath(""));
            }
        }
}
