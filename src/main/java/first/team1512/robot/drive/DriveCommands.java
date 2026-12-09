package first.team1512.robot.drive;

import org.wpilib.command2.Command;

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
}
