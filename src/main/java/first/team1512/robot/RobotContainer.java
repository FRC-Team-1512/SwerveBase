// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.team1512.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import first.team1512.robot.drive.DriveCommands;
import first.team1512.robot.drive.DriveTeleop;
import first.team1512.robot.drive.DriveTuningCommands;
import first.team1512.robot.drive.Drivetrain;

public class RobotContainer {

  public static final CommandXboxController driver = new CommandXboxController(0);

  public static final CommandXboxController tuner = new CommandXboxController(4);

  private final Drivetrain drivetrain;
  private final DriveCommands driveCommands;
  private final DriveTuningCommands driveTuningCommands;


  public RobotContainer() {
    drivetrain = new Drivetrain();
    driveCommands = new DriveCommands(drivetrain);
    driveTuningCommands = new DriveTuningCommands(drivetrain);
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(new DriveTeleop(drivetrain));
    driver.b().onTrue(driveCommands.zeroIMU());
    driver.dpadUp().onTrue(driveCommands.snapHeading(Rotation2d.fromDegrees(0)));
    driver.dpadLeft().onTrue(driveCommands.snapHeading(Rotation2d.fromDegrees(90)));
    driver.dpadDown().onTrue(driveCommands.snapHeading(Rotation2d.fromDegrees(180)));
    driver.dpadRight().onTrue(driveCommands.snapHeading(Rotation2d.fromDegrees(270)));

    driver.a().onTrue(driveCommands.resetPose(new Pose2d()));

    // driver.rightTrigger().whileTrue(driveCommands.goToPose(new Pose2d()));
    driver.leftTrigger().whileTrue(driveCommands.goToPose(new Pose2d(3.6576 - (0.97155 / 2 + 0.1), 4.0259, Rotation2d.fromDegrees(0.0))));

    tuner.rightBumper().whileTrue(driveTuningCommands.tuneWheelDiameter());
    tuner.rightTrigger().whileTrue(driveTuningCommands.runRotationSysId());
    tuner.leftBumper().whileTrue(driveTuningCommands.runLinearSysId());
    tuner.leftTrigger().whileTrue(driveTuningCommands.runSteerSysId());
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
