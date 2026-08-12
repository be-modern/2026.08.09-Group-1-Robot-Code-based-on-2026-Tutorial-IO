// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.CANId;
import frc.robot.Constants.DriveConstants;

/**
 * TalonFX (Kraken/Falcon) drivetrain. {@code SensorToMechanismRatio} is set to the gear ratio so
 * position/velocity are reported in wheel rotations, which we convert to meters. Closed-loop
 * velocity uses Phoenix 6 {@link VelocityVoltage}.
 */
public class DriveIOTalonFX implements DriveIO {
  private static final double WHEEL_CIRCUM_METERS = DriveConstants.WHEEL_CIRCUMFERENCE.in(Meters);

  private final TalonFX leftLeader = new TalonFX(CANId.DRIVE_LEFT_LEADER);
  private final TalonFX leftFollower = new TalonFX(CANId.DRIVE_LEFT_FOLLOWER);
  private final TalonFX rightLeader = new TalonFX(CANId.DRIVE_RIGHT_LEADER);
  private final TalonFX rightFollower = new TalonFX(CANId.DRIVE_RIGHT_FOLLOWER);

  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0).withSlot(0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  public DriveIOTalonFX() {
    configure(leftLeader, false);
    configure(leftFollower, false);
    configure(rightLeader, true);
    configure(rightFollower, true);
  }

  private void configure(TalonFX motor, boolean inverted) {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.Feedback.SensorToMechanismRatio = DriveConstants.GEAR_RATIO;
    config.CurrentLimits.StatorCurrentLimit = DriveConstants.CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Slot0.kP = DriveConstants.kP;
    config.Slot0.kI = DriveConstants.kI;
    config.Slot0.kD = DriveConstants.kD;
    config.Slot0.kS = DriveConstants.kS;
    config.Slot0.kV = DriveConstants.kV;
    config.Slot0.kA = DriveConstants.kA;
    motor.getConfigurator().apply(config);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.leftPositionMeters = leftLeader.getPosition().getValueAsDouble() * WHEEL_CIRCUM_METERS;
    inputs.leftVelocityMetersPerSec =
        leftLeader.getVelocity().getValueAsDouble() * WHEEL_CIRCUM_METERS;
    inputs.leftAppliedVolts = leftLeader.getMotorVoltage().getValueAsDouble();
    inputs.leftCurrentAmps = leftLeader.getStatorCurrent().getValueAsDouble();

    inputs.rightPositionMeters = rightLeader.getPosition().getValueAsDouble() * WHEEL_CIRCUM_METERS;
    inputs.rightVelocityMetersPerSec =
        rightLeader.getVelocity().getValueAsDouble() * WHEEL_CIRCUM_METERS;
    inputs.rightAppliedVolts = rightLeader.getMotorVoltage().getValueAsDouble();
    inputs.rightCurrentAmps = rightLeader.getStatorCurrent().getValueAsDouble();
  }

  @Override
  public void setVelocity(double leftMetersPerSec, double rightMetersPerSec) {
    double leftRps = leftMetersPerSec / WHEEL_CIRCUM_METERS;
    double rightRps = rightMetersPerSec / WHEEL_CIRCUM_METERS;
    leftLeader.setControl(velocityRequest.withVelocity(leftRps));
    leftFollower.setControl(velocityRequest.withVelocity(leftRps));
    rightLeader.setControl(velocityRequest.withVelocity(rightRps));
    rightFollower.setControl(velocityRequest.withVelocity(rightRps));
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    leftLeader.setControl(voltageRequest.withOutput(leftVolts));
    leftFollower.setControl(voltageRequest.withOutput(leftVolts));
    rightLeader.setControl(voltageRequest.withOutput(rightVolts));
    rightFollower.setControl(voltageRequest.withOutput(rightVolts));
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
    leftLeader.getConfigurator().apply(slot);
    leftFollower.getConfigurator().apply(slot);
    rightLeader.getConfigurator().apply(slot);
    rightFollower.getConfigurator().apply(slot);
  }

  @Override
  public void setBrakeMode(boolean brake) {
    NeutralModeValue mode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    leftLeader.setNeutralMode(mode);
    leftFollower.setNeutralMode(mode);
    rightLeader.setNeutralMode(mode);
    rightFollower.setNeutralMode(mode);
  }

  @Override
  public void stop() {
    leftLeader.stopMotor();
    leftFollower.stopMotor();
    rightLeader.stopMotor();
    rightFollower.stopMotor();
  }
}
