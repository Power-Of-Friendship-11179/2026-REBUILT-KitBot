// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import static frc.robot.Constants.OperatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.CANDriveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class Drive extends Command {
  /** Creates a new Drive. */
  CANDriveSubsystem driveSubsystem;
  CommandXboxController controller;

  public Drive(CANDriveSubsystem driveSystem, CommandXboxController driverController) {
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(driveSystem);
    driveSubsystem = driveSystem;
    controller = driverController;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
  }

  // Called every time the scheduler runs while the command is scheduled.
  // The Y axis of the controller is inverted so that pushing the
  // stick away from you (a negative value) drives the robot forwards (a positive
  // value). The X axis is scaled down so the rotation is more easily
  // controllable.
  @Override
  public void execute() {
    double xSpeed = MathUtil.applyDeadband(-controller.getLeftY() * DRIVE_SCALING, DRIVE_DEADBAND);
    double zRotation = MathUtil.applyDeadband(-controller.getRightX() * ROTATION_SCALING, DRIVE_DEADBAND);

    // TODO: clean this up
    // left bumper is 100%
    // left trigger is 60%
    // normal is 80%
    if (controller.leftTrigger().getAsBoolean()) {
      xSpeed *= 0.6;
      zRotation *= 0.6;
    }
    else if (!controller.leftBumper().getAsBoolean()) {
      xSpeed *= 0.75;
      zRotation *= 0.75;
    }
    //driveSubsystem.gyroStabilizedArcadeDrive(xSpeed, zRotation);
    driveSubsystem.velocityBalancedArcadeDrive(xSpeed, zRotation);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    driveSubsystem.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
