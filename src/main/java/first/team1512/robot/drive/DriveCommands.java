package first.team1512.robot.drive;

import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Rotation2d;

public class DriveCommands {
    Drivetrain drivetrain;

    public DriveCommands(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
    }

    public Command zeroIMU() {
        return drivetrain.runOnce(() -> {
            drivetrain.zeroIMU();
        });
    }

    public Command snapHeading(Rotation2d target) {
        return drivetrain.runOnce(() -> {
            drivetrain.snapHeading(target);
        });
    }
}
