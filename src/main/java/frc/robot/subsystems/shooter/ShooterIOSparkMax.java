// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANId;
import frc.robot.Constants.ShooterConstants;

/**
 * SparkMax/NEO shooter flywheel: a single motor running closed-loop velocity in motor RPM. The NEO
 * encoder natively reports RPM, so no conversion factors are applied.
 */
public class ShooterIOSparkMax implements ShooterIO {
  private final SparkMax motor = new SparkMax(CANId.SHOOTER, MotorType.kBrushless);

  public ShooterIOSparkMax() {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(ShooterConstants.INVERTED)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(ShooterConstants.CURRENT_LIMIT_AMPS);
    config
        .closedLoop
        .pid(ShooterConstants.kP, ShooterConstants.kI, ShooterConstants.kD)
        .outputRange(0.0, 1.0);
    config
        .closedLoop
        .feedForward
        .kS(ShooterConstants.kS)
        .kV(ShooterConstants.kV)
        .kA(ShooterConstants.kA);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.velocityRpm = motor.getEncoder().getVelocity();
    inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
    inputs.currentAmps = motor.getOutputCurrent();
  }

  @Override
  public void setVelocity(double rpm) {
    motor.getClosedLoopController().setSetpoint(rpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  @Override
  public void setVoltage(double volts) {
    motor.setVoltage(volts);
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.closedLoop.pid(kP, kI, kD);
    config.closedLoop.feedForward.kS(kS).kV(kV).kA(kA);
    motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
