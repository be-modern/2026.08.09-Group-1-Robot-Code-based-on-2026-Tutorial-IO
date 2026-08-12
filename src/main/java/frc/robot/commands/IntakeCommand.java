// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.intake.Intake;

/**
 * Intake FUEL: run the intake roller inward and gently index it up the hopper. Runs until cancelled
 * (e.g. the button is released); on end it stops both mechanisms.
 */
public class IntakeCommand extends Command {
  private final Intake intake;
  // private final Hopper hopper;

  public IntakeCommand(Intake intake) {//, Hopper hopper
    this.intake = intake;
    // this.hopper = hopper;
    addRequirements(intake);//, hopper
  }

  @Override
  public void execute() {
    intake.intake();
    // hopper.index();
  }

  @Override
  public void end(boolean interrupted) {
    intake.stop();
    // hopper.stop();
  }
}
