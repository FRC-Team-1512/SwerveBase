// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.team1512.robot;

import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.geometry.Rotation2d;

import first.team1512.robot.drive.DriveCommands;
import first.team1512.robot.drive.DriveTeleop;
import first.team1512.robot.drive.Drivetrain;
import first.team1512.robot.turt.Turt;

public class RobotContainer {

  public static final CommandXboxController driver = new CommandXboxController(0);

  private final Drivetrain drivetrain;
  private final Turt turt;
  private final DriveCommands driveCommands;


  public RobotContainer() {
    drivetrain = new Drivetrain();
    driveCommands = new DriveCommands(drivetrain);
    turt = new Turt(drivetrain::getHeading, drivetrain::getPose);
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(new DriveTeleop(drivetrain));
    driver.b().onTrue(driveCommands.zeroIMU());
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
