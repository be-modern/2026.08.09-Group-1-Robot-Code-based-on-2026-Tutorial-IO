// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.VictorSPXControlMode;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.CANId;
import frc.robot.Constants.ShooterConstants;

/**
 * VictorSPX shooter flywheel, using the WPILib-integrated {@link WPI_VictorSPX} wrapper. The
 * VictorSPX has no encoder and no onboard PID, so this IO is open-loop: velocity requests are
 * turned into a voltage with a kS/kV feedforward, and velocity/current inputs are left at zero. Use
 * SparkMax or TalonFX for real closed-loop control.
 */
public class ShooterIOVictorSPX implements ShooterIO {
  private static final double NOMINAL_VOLTS = 12.0;

  private final WPI_VictorSPX motor = new WPI_VictorSPX(CANId.SHOOTER);

  private double kS = ShooterConstants.kS;
  private double kV = ShooterConstants.kV;

  public ShooterIOVictorSPX() {
    motor.configFactoryDefault();
    motor.setNeutralMode(NeutralMode.Coast);
    motor.setInverted(ShooterConstants.INVERTED);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    // No encoder on a VictorSPX: only applied voltage is observable.
    inputs.appliedVolts = motor.getMotorOutputVoltage();
  }

  @Override
  public void setVelocity(double rpm) {
    // Open-loop: approximate the required voltage with a kS/kV feedforward.
    double volts = rpm <= 0.0 ? 0.0 : kS + kV * rpm;
    setVoltage(volts);
  }

  @Override
  public void setVoltage(double volts) {
    motor.set(VictorSPXControlMode.PercentOutput, MathUtil.clamp(volts / NOMINAL_VOLTS, -1.0, 1.0));
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    // Only the feedforward terms apply to an open-loop VictorSPX.
    this.kS = kS;
    this.kV = kV;
  }

  @Override
  public void stop() {
    motor.set(VictorSPXControlMode.PercentOutput, 0.0);
  }
}
