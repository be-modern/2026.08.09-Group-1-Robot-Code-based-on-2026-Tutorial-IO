// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANId;
import frc.robot.Constants.IntakeConstants;

/** SparkMax/NEO intake: a single roller run open-loop by duty cycle. */
public class IntakeIOSparkMax implements IntakeIO {
  private final SparkMax motor = new SparkMax(CANId.INTAKE, MotorType.kBrushed);
  // private final RelativeEncoder encoder = motor.getEncoder();

  public IntakeIOSparkMax() {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(IntakeConstants.INVERTED)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(IntakeConstants.CURRENT_LIMIT_AMPS);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // inputs.velocityRpm = encoder.getVelocity();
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
