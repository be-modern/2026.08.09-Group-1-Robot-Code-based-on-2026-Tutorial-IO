// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hopper;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.HopperConstants;
import org.littletonrobotics.junction.Logger;

/**
 * Hopper / conveyor subsystem. Holds a {@link HopperIO} (real hardware or simulation) and the
 * AutoLogged inputs, and exposes open-loop index/feed/reverse commands. It contains no vendor code:
 * swapping SparkMax/TalonFX/VictorSPX/Sim happens entirely in {@code RobotContainer}.
 */
public class Hopper extends SubsystemBase {
  private final HopperIO io;
  private final HopperIOInputsAutoLogged inputs = new HopperIOInputsAutoLogged();

  public Hopper(HopperIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Hopper", inputs);
  }

  /** Index FUEL through the hopper at the indexing duty cycle. */
  public void index() {
    io.setDutyCycle(HopperConstants.INDEX_DUTY_CYCLE);
  }

  /** Feed FUEL up into the shooter at the feeding duty cycle. */
  public void feed() {
    io.setDutyCycle(HopperConstants.FEED_DUTY_CYCLE * -1);
  }

  /** Run the hopper backwards to clear a jam. */
  public void reverse() {
    io.setDutyCycle(HopperConstants.REVERSE_DUTY_CYCLE);
  }

  public void stop() {
    io.stop();
  }
}
