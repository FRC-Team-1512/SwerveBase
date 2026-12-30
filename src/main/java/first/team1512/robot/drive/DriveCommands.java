package first.team1512.robot.drive;

import static org.wpilib.units.Units.RadiansPerSecond;

import org.wpilib.command2.Command;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import first.team1512.robot.util.SqrtController;

public class DriveCommands {
    private final Drivetrain drivetrain;
    private final SqrtController translationController;
    private final SqrtController rotationController;

    public DriveCommands(Drivetrain drivetrain) {
        this.drivetrain = drivetrain;
        translationController = new SqrtController(7.0, 4.0, 2.5)
            .withSmoothingFactorP(6)
            .withErrorDeadband(0.002)
            .withToleranceRange(0.005);
        rotationController = new SqrtController(DriveConstants.Tunable.HEADING_MAX_DECEL_RAD_PER_SEC_SQ, DriveConstants.Tunable.HEADING_MAX_SPEED_RAD_PER_SEC, DriveConstants.Tunable.HEADING_KP)
            .withSmoothingFactorP(8)
            .withErrorDeadband(Math.toRadians(1.0))
            .withToleranceRange(Math.toRadians(1.5))
            .withFinalSpeed(0.15);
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

    public Command resetPose(Pose2d newPose) {
        return drivetrain.runOnce(() -> {
            drivetrain.resetPose(newPose);
        })
        .onlyWhile(RobotState::isDisabled)
        .onlyIf(RobotState::isDisabled)
        .ignoringDisable(true);
    } // temporary :)

    public Command goToPose(Pose2d targetPose) {
        return drivetrain.run(() -> {
            Pose2d curr = drivetrain.getPose();
            Translation2d direction = targetPose.getTranslation().minus(curr.getTranslation());
            double translationErr = direction.getNorm();
            double vTowardsTarget = direction.getAngle().map(a -> drivetrain.getFieldRelativeVelocity().dot(new Translation2d(1.0, a))).orElse(0.0);
            double translationCorrection = translationController.calculateLinear(0.0, translationErr, vTowardsTarget);
            double rotationCorrection = rotationController.calculateRotation(curr.getRotation().getRadians(), targetPose.getRotation().getRadians());
            Translation2d setpointVel = direction.getAngle().map(a -> new Translation2d(translationCorrection, a)).orElse(Translation2d.ZERO);
            drivetrain.driveAutomatedField(new ChassisVelocities(setpointVel.getX(), setpointVel.getY(), rotationCorrection));
        })
        .until(() -> {
            Pose2d curr = drivetrain.getPose();
            Translation2d direction = targetPose.getTranslation().minus(curr.getTranslation());
            double translationErr = direction.getNorm();
            return translationController.atGoalLinear(translationErr, 0.0, drivetrain.getFieldRelativeVelocity().getNorm()) 
                && rotationController.atGoalRotation(curr.getRotation().getRadians(), targetPose.getRotation().getRadians(), drivetrain.getGyroOmega().in(RadiansPerSecond));
        })
        .finallyDo(() -> drivetrain.driveAutomatedRobot(new ChassisVelocities()));
    }
}
