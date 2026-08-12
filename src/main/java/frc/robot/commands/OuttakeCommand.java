// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.intake.Intake;

/**
 * Outtake (eject) FUEL: run the intake roller outward and reverse the hopper to spit FUEL back out
 * / unjam. Runs until cancelled; on end it stops both mechanisms.
 */
public class OuttakeCommand extends Command {
  private final Intake intake;
  // private final Hopper hopper;

  public OuttakeCommand(Intake intake) {
    this.intake = intake;
    // this.hopper = hopper;
    addRequirements(intake);
  }

  @Override
  public void execute() {
    intake.eject();
    // hopper.reverse();
  }

  @Override
  public void end(boolean interrupted) {
    intake.stop();
    // hopper.stop();
  }
}
