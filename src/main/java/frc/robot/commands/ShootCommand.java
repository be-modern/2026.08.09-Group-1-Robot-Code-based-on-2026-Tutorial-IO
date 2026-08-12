// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.shooter.Shooter;

/**
 * Simple shooting sequence: spin the flywheel up and, only once it has reached speed, run the
 * hopper to feed FUEL into it. Runs until cancelled (e.g. the button is released); on end it stops
 * both mechanisms.
 */
public class ShootCommand extends Command {
  private final Shooter shooter;
  private final Hopper hopper;

  public ShootCommand(Shooter shooter, Hopper hopper) {
    this.shooter = shooter;
    this.hopper = hopper;
    addRequirements(shooter, hopper);
  }

  @Override
  public void initialize() {
    shooter.spinUp();
  }

  @Override
  public void execute() {
    shooter.spinUp();
    if (shooter.atSpeed()) {
      hopper.feed();
    } else {
      hopper.stop();
    }
  }

  @Override
  public void end(boolean interrupted) {
    hopper.stop();
    shooter.stop();
  }
}
