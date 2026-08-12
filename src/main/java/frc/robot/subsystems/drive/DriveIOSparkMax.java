// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANId;
import frc.robot.Constants.DriveConstants;

/** SparkMax/NEO drivetrain: two leaders, each with a follower, closed-loop velocity in m/s. */
public class DriveIOSparkMax implements DriveIO {
  private static final double POSITION_FACTOR_METERS =
      DriveConstants.WHEEL_CIRCUMFERENCE.in(Meters) / DriveConstants.GEAR_RATIO;
  private static final double VELOCITY_FACTOR_MPS = POSITION_FACTOR_METERS / 60.0;

  private final SparkMax leftLeader = new SparkMax(CANId.DRIVE_LEFT_LEADER, MotorType.kBrushless);
  private final SparkMax leftFollower =
      new SparkMax(CANId.DRIVE_LEFT_FOLLOWER, MotorType.kBrushless);
  private final SparkMax rightLeader = new SparkMax(CANId.DRIVE_RIGHT_LEADER, MotorType.kBrushless);
  private final SparkMax rightFollower =
      new SparkMax(CANId.DRIVE_RIGHT_FOLLOWER, MotorType.kBrushless);

  private final SparkClosedLoopController leftController = leftLeader.getClosedLoopController();
  private final SparkClosedLoopController rightController = rightLeader.getClosedLoopController();
  private final RelativeEncoder leftEncoder = leftLeader.getEncoder();
  private final RelativeEncoder rightEncoder = rightLeader.getEncoder();

  public DriveIOSparkMax() {
    configureLeader(leftLeader, false);
    configureLeader(rightLeader, true);
    configureFollower(leftFollower, CANId.DRIVE_LEFT_LEADER);
    configureFollower(rightFollower, CANId.DRIVE_RIGHT_LEADER);
  }

  private void configureLeader(SparkMax leader, boolean inverted) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(inverted)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(DriveConstants.CURRENT_LIMIT_AMPS);
    config
        .encoder
        .positionConversionFactor(POSITION_FACTOR_METERS)
        .velocityConversionFactor(VELOCITY_FACTOR_MPS);
    config
        .closedLoop
        .pid(DriveConstants.kP, DriveConstants.kI, DriveConstants.kD)
        .outputRange(-1.0, 1.0);
    config.closedLoop.feedForward.kS(DriveConstants.kS).kV(DriveConstants.kV).kA(DriveConstants.kA);
    leader.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  private void configureFollower(SparkMax follower, int leaderId) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit(DriveConstants.CURRENT_LIMIT_AMPS)
        .follow(leaderId);
    follower.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    inputs.leftPositionMeters = leftEncoder.getPosition();
    inputs.leftVelocityMetersPerSec = leftEncoder.getVelocity();
    inputs.leftAppliedVolts = leftLeader.getAppliedOutput() * leftLeader.getBusVoltage();
    inputs.leftCurrentAmps = leftLeader.getOutputCurrent();

    inputs.rightPositionMeters = rightEncoder.getPosition();
    inputs.rightVelocityMetersPerSec = rightEncoder.getVelocity();
    inputs.rightAppliedVolts = rightLeader.getAppliedOutput() * rightLeader.getBusVoltage();
    inputs.rightCurrentAmps = rightLeader.getOutputCurrent();
  }

  @Override
  public void setVelocity(double leftMetersPerSec, double rightMetersPerSec) {
    leftController.setSetpoint(leftMetersPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
    rightController.setSetpoint(rightMetersPerSec, ControlType.kVelocity, ClosedLoopSlot.kSlot0);
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    leftLeader.setVoltage(leftVolts);
    rightLeader.setVoltage(rightVolts);
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.closedLoop.pid(kP, kI, kD);
    config.closedLoop.feedForward.kS(kS).kV(kV).kA(kA);
    leftLeader.configure(
        config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    rightLeader.configure(
        config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void setBrakeMode(boolean brake) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    for (SparkMax motor : new SparkMax[] {leftLeader, leftFollower, rightLeader, rightFollower}) {
      motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
  }

  @Override
  public void stop() {
    leftLeader.stopMotor();
    rightLeader.stopMotor();
  }
}
