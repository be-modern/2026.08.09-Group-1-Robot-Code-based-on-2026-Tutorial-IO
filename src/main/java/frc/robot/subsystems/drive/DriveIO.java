// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for the differential drivetrain. Every concrete controller (SparkMax,
 * TalonFX, VictorSPX) and the physics simulation implements this same interface, so {@link Drive}
 * never touches vendor APIs directly.
 */
public interface DriveIO {
  /**
   * Sensor/actuator state sampled once per loop. {@code @AutoLog} generates {@code
   * DriveIOInputsAutoLogged}, which serializes these fields for logging and replay.
   */
  @AutoLog
  class DriveIOInputs {
    public double leftPositionMeters = 0.0;
    public double leftVelocityMetersPerSec = 0.0;
    public double leftAppliedVolts = 0.0;
    public double leftCurrentAmps = 0.0;

    public double rightPositionMeters = 0.0;
    public double rightVelocityMetersPerSec = 0.0;
    public double rightAppliedVolts = 0.0;
    public double rightCurrentAmps = 0.0;
  }

  /** Read the latest hardware state into {@code inputs}. */
  default void updateInputs(DriveIOInputs inputs) {}

  /** Run each side to a closed-loop velocity setpoint, in meters/second. */
  default void setVelocity(double leftMetersPerSec, double rightMetersPerSec) {}

  /** Run each side open-loop at the given voltage. */
  default void setVoltage(double leftVolts, double rightVolts) {}

  /** Update the velocity PID + kS/kV/kA feedforward gains live (tuning). */
  default void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {}

  /** Set the idle mode: brake (true) or coast (false). */
  default void setBrakeMode(boolean brake) {}

  /** Stop both sides. */
  default void stop() {}
}
