// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

/**
 * Single-roller intake subsystem. Holds an {@link IntakeIO} (real hardware or simulation) and the
 * AutoLogged inputs, and exposes open-loop intake/eject actions. It contains no vendor code:
 * swapping SparkMax/TalonFX/VictorSPX/Sim happens entirely in {@code RobotContainer}.
 */
public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
  }

  /** Run the roller inward to pull FUEL into the robot. */
  public void intake() {
    io.setDutyCycle(IntakeConstants.INTAKE_DUTY_CYCLE);
  }

  /** Run the roller outward to spit FUEL back out. */
  public void eject() {
    io.setDutyCycle(IntakeConstants.EJECT_DUTY_CYCLE);
  }

  public void stop() {
    io.stop();
  }
}
