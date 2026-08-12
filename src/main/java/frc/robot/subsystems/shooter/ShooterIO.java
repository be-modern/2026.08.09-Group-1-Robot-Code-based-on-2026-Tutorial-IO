// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the shooter flywheel. Every concrete controller (SparkMax, TalonFX,
 * VictorSPX) and the physics simulation implements this same interface, so {@link Shooter} never
 * touches vendor APIs directly.
 */
public interface ShooterIO {
  /**
   * Sensor/actuator state sampled once per loop. {@code @AutoLog} generates {@code
   * ShooterIOInputsAutoLogged}, which serializes these fields for logging and replay.
   */
  @AutoLog
  class ShooterIOInputs {
    public double velocityRpm = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    
    public double TgtSpd = 0.0;
  }

  /** Read the latest hardware state into {@code inputs}. */
  default void updateInputs(ShooterIOInputs inputs) {}

  /** Run the flywheel to a closed-loop velocity setpoint, in motor RPM. */
  default void setVelocity(double rpm) {}

  /** Run the flywheel open-loop at the given voltage. */
  default void setVoltage(double volts) {}

  /** Update the velocity PID + kS/kV/kA feedforward gains live (tuning). */
  default void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {}

  /** Stop the flywheel. */
  default void stop() {}
}
