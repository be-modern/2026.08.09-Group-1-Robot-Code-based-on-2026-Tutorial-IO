// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.VictorSPXControlMode;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.CANId;
import frc.robot.Constants.DriveConstants;

/**
 * VictorSPX drivetrain (e.g. CIM motors), using the WPILib-integrated {@link WPI_VictorSPX}
 * wrapper. The VictorSPX has no encoder and no onboard PID, so this IO is open-loop: velocity
 * requests are turned into a voltage with a kS/kV feedforward, and position/velocity/current inputs
 * are left at zero. Use SparkMax or TalonFX for real closed-loop control.
 */
public class DriveIOVictorSPX implements DriveIO {
  private static final double NOMINAL_VOLTS = 12.0;

  private final WPI_VictorSPX leftLeader = new WPI_VictorSPX(CANId.DRIVE_LEFT_LEADER);
  // private final WPI_VictorSPX leftFollower = new WPI_VictorSPX(CANId.DRIVE_LEFT_FOLLOWER);
  private final WPI_VictorSPX rightLeader = new WPI_VictorSPX(CANId.DRIVE_RIGHT_LEADER);
  // private final WPI_VictorSPX rightFollower = new WPI_VictorSPX(CANId.DRIVE_RIGHT_FOLLOWER);

  private double kS = DriveConstants.kS;
  private double kV = DriveConstants.kV;

  public DriveIOVictorSPX() {
    configure(leftLeader, false);
    // configure(leftFollower, false);
    configure(rightLeader, true);
    // configure(rightFollower, true);
  }

  private void configure(WPI_VictorSPX motor, boolean inverted) {
    motor.configFactoryDefault();
    motor.setNeutralMode(NeutralMode.Brake);
    motor.setInverted(inverted);
  }

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    // No encoder on a VictorSPX: only applied voltage is observable.
    inputs.leftAppliedVolts = leftLeader.getMotorOutputVoltage();
    inputs.rightAppliedVolts = rightLeader.getMotorOutputVoltage();
  }

  @Override
  public void setVelocity(double leftMetersPerSec, double rightMetersPerSec) {
    setVoltage(feedforwardVolts(leftMetersPerSec), feedforwardVolts(rightMetersPerSec));
  }

  private double feedforwardVolts(double metersPerSec) {
    if (metersPerSec == 0.0) {
      return 0.0;
    }
    return Math.signum(metersPerSec) * kS + kV * metersPerSec;
  }

  @Override
  public void setVoltage(double leftVolts, double rightVolts) {
    setPercent(leftVolts / NOMINAL_VOLTS, rightVolts / NOMINAL_VOLTS);
  }

  private void setPercent(double leftPercent, double rightPercent) {
    leftPercent = MathUtil.clamp(leftPercent*1.7, -1.0, 1.0);
    rightPercent = MathUtil.clamp(rightPercent*1.7, -1.0, 1.0);
    leftLeader.set(VictorSPXControlMode.PercentOutput, leftPercent);
    // leftFollower.set(VictorSPXControlMode.PercentOutput, leftPercent);
    rightLeader.set(VictorSPXControlMode.PercentOutput, rightPercent);
    // rightFollower.set(VictorSPXControlMode.PercentOutput, rightPercent);
    SmartDashboard.putNumber("leftPercent",leftPercent);
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    // Only the feedforward terms apply to an open-loop VictorSPX.
    this.kS = kS;
    this.kV = kV;
  }

  @Override
  public void setBrakeMode(boolean brake) {
    NeutralMode mode = brake ? NeutralMode.Brake : NeutralMode.Coast;
    leftLeader.setNeutralMode(mode);
    // leftFollower.setNeutralMode(mode);
    rightLeader.setNeutralMode(mode);
    // rightFollower.setNeutralMode(mode);
  }

  @Override
  public void stop() {
    setPercent(0.0, 0.0);
  }
}
