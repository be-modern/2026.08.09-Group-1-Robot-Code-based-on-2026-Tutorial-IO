// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.Drive;
import java.util.function.DoubleSupplier;

/**
 * Default teleop drive command. Reads a forward/back axis and a turn axis (typically the two
 * joysticks of a gamepad), applies a deadband, scales them to the drivetrain's max linear/angular
 * speeds, and hands them to the drivetrain as an arcade command.
 */
public class DriveCommand extends Command {
  private static final double DEADBAND = 0.1;

  private final Drive drivetrain;
  private final DoubleSupplier forwardSupplier;
  private final DoubleSupplier turnSupplier;

  public DriveCommand(
      Drive drivetrain, DoubleSupplier forwardSupplier, DoubleSupplier turnSupplier) {
    this.drivetrain = drivetrain;
    this.forwardSupplier = forwardSupplier;
    this.turnSupplier = turnSupplier;
    addRequirements(drivetrain);
  }

  @Override
  public void execute() {
    double forward = MathUtil.applyDeadband(forwardSupplier.getAsDouble(), DEADBAND);
    double turn = MathUtil.applyDeadband(turnSupplier.getAsDouble(), DEADBAND);

    drivetrain.setArcadeSpeed(
        DriveConstants.MAX_LINEAR_SPEED.times(forward),
        DriveConstants.MAX_ANGULAR_SPEED.times(turn));
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }
}
