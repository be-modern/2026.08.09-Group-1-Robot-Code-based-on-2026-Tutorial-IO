// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hopper;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANId;
import frc.robot.Constants.HopperConstants;

/** SparkMax/NEO hopper: a single motor run open-loop by duty cycle. */
public class HopperIOSparkMax implements HopperIO {
  private final SparkMax motor = new SparkMax(CANId.HOPPER, MotorType.kBrushless);
  private final RelativeEncoder encoder = motor.getEncoder();

  public HopperIOSparkMax() {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(HopperConstants.INVERTED)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(HopperConstants.CURRENT_LIMIT_AMPS);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    inputs.velocityRpm = encoder.getVelocity();
    inputs.appliedVolts = motor.getAppliedOutput() * motor.getBusVoltage();
    inputs.currentAmps = motor.getOutputCurrent();
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    motor.set(dutyCycle);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
