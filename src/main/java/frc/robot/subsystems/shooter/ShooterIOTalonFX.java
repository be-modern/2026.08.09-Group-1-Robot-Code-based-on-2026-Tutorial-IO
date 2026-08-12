// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.CANId;
import frc.robot.Constants.ShooterConstants;

/**
 * TalonFX (Kraken/Falcon) shooter flywheel. Direct-drive, so {@code SensorToMechanismRatio} is 1.0
 * and rotor rotations equal flywheel rotations. Closed-loop velocity uses Phoenix 6 {@link
 * VelocityVoltage}, whose native units are rotations/second.
 */
public class ShooterIOTalonFX implements ShooterIO {
  private final TalonFX motor = new TalonFX(CANId.SHOOTER);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  public ShooterIOTalonFX() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        ShooterConstants.INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.Feedback.SensorToMechanismRatio = 1.0;
    config.CurrentLimits.StatorCurrentLimit = ShooterConstants.CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;

    config.CurrentLimits.SupplyCurrentLimit = ShooterConstants.CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Slot0.kP = ShooterConstants.kP;
    config.Slot0.kI = ShooterConstants.kI;
    config.Slot0.kD = ShooterConstants.kD;
    config.Slot0.kS = ShooterConstants.kS;
    config.Slot0.kV = ShooterConstants.kV;
    config.Slot0.kA = ShooterConstants.kA;
    motor.getConfigurator().apply(config);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    inputs.velocityRpm = motor.getVelocity().getValueAsDouble() * 60.0;
    inputs.appliedVolts = motor.getMotorVoltage().getValueAsDouble();
    inputs.currentAmps = motor.getStatorCurrent().getValueAsDouble();
  }

  @Override
  public void setVelocity(double rpm) {
    motor.setControl(velocityRequest.withVelocity(rpm / 1.0));//60.0
  }

  @Override
  public void setVoltage(double volts) {
    motor.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    Slot0Configs slot = new Slot0Configs();
    slot.kP = kP;
    slot.kI = kI;
    slot.kD = kD;
    slot.kS = kS;
    slot.kV = kV;
    slot.kA = kA;
    motor.getConfigurator().apply(slot);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
