// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.intake;

import com.ctre.phoenix.motorcontrol.NeutralMode;
import com.ctre.phoenix.motorcontrol.VictorSPXControlMode;
import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.CANId;
import frc.robot.Constants.IntakeConstants;

/**
 * VictorSPX intake (e.g. a CIM/BAG roller), using the WPILib-integrated {@link WPI_VictorSPX}
 * wrapper. The VictorSPX has no encoder and no current feedback, so only applied voltage is
 * observable: velocity and current inputs are left at zero. The roller is run open-loop by duty
 * cycle.
 */
public class IntakeIOVictorSPX implements IntakeIO {
  private final WPI_VictorSPX motor = new WPI_VictorSPX(CANId.INTAKE);

  public IntakeIOVictorSPX() {
    motor.configFactoryDefault();
    motor.setNeutralMode(NeutralMode.Coast);
    motor.setInverted(IntakeConstants.INVERTED);
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    // No encoder or current feedback on a VictorSPX: only applied voltage is observable.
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
