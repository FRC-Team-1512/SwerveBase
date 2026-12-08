// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.team1512.robot;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;

import first.team1512.robot.drive.DriveCommand;
import first.team1512.robot.drive.Drivetrain;

public class RobotContainer {

  public static final CommandXboxController driver = new CommandXboxController(0);

  private final Drivetrain drivetrain;


  public RobotContainer() {
    drivetrain = new Drivetrain();
    configureBindings();
  }

  private void configureBindings() {
    drivetrain.setDefaultCommand(new DriveCommand(drivetrain));
  }

  public Command getAutonomousCommand() {
    return Commands.print("No autonomous command configured");
  }
}
