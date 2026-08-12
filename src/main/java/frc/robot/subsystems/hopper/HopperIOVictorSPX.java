// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hopper;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.VictorSPXControlMode;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.CANId;
import frc.robot.Constants.HopperConstants;

/**
 * VictorSPX hopper (e.g. a CIM or BAG conveyor), using the WPILib-integrated {@link WPI_VictorSPX}
 * wrapper. The VictorSPX has no encoder, so this IO is open-loop only: duty cycle maps directly to
 * percent output, and velocity/current inputs are left at zero. Only applied voltage is observable.
 * Use SparkMax or TalonFX for sensor feedback.
 */
public class HopperIOVictorSPX implements HopperIO {
  private final WPI_VictorSPX motor = new WPI_VictorSPX(CANId.HOPPER);

  public HopperIOVictorSPX() {
    motor.configFactoryDefault();
    motor.setNeutralMode(NeutralMode.Brake);
    motor.setInverted(HopperConstants.INVERTED);
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    // No encoder on a VictorSPX: only applied voltage is observable.
    inputs.appliedVolts = motor.getMotorOutputVoltage();
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    motor.set(VictorSPXControlMode.PercentOutput, MathUtil.clamp(dutyCycle, -1.0, 1.0));
  }

  @Override
  public void stop() {
    setDutyCycle(0.0);
  }
}
