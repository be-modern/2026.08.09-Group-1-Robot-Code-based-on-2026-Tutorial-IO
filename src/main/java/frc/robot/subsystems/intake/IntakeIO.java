// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the single-roller intake. Every concrete controller (SparkMax, TalonFX,
 * VictorSPX) and the physics simulation implements this same interface, so {@link Intake} never
 * touches vendor APIs directly.
 */
public interface IntakeIO {
  /**
   * Sensor/actuator state sampled once per loop. {@code @AutoLog} generates {@code
   * IntakeIOInputsAutoLogged}, which serializes these fields for logging and replay.
   */
  @AutoLog
  class IntakeIOInputs {
    public double velocityRpm = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Read the latest hardware state into {@code inputs}. */
  default void updateInputs(IntakeIOInputs inputs) {}

  /** Run the roller open-loop at the given duty cycle, in the range -1..1. */
  default void setDutyCycle(double dutyCycle) {}

  /** Stop the roller. */
  default void stop() {}
}
