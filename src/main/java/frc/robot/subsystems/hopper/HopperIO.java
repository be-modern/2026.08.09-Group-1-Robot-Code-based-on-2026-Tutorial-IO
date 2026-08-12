// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hopper;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the single hopper/conveyor motor. Every concrete controller (SparkMax,
 * TalonFX, VictorSPX) and the physics simulation implements this same interface, so {@link Hopper}
 * never touches vendor APIs directly.
 */
public interface HopperIO {
  /**
   * Sensor/actuator state sampled once per loop. {@code @AutoLog} generates {@code
   * HopperIOInputsAutoLogged}, which serializes these fields for logging and replay.
   */
  @AutoLog
  class HopperIOInputs {
    public double velocityRpm = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Read the latest hardware state into {@code inputs}. */
  default void updateInputs(HopperIOInputs inputs) {}

  /** Run the motor open-loop at the given duty cycle, in [-1, 1]. */
  default void setDutyCycle(double dutyCycle) {}

  /** Stop the motor. */
  default void stop() {}
}
