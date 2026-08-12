// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.hopper;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics-simulated hopper: a single {@link DCMotorSim} (one NEO) driven open-loop. Duty cycle is
 * scaled to a voltage so the same {@link Hopper} logic runs identically on the real robot and in
 * the simulator.
 */
public class HopperIOSim implements HopperIO {
  private static final double LOOP_PERIOD_SEC = 0.02;

  private final DCMotorSim sim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(DCMotor.getNEO(1), 0.001, 1.0), DCMotor.getNEO(1));

  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SEC);

    inputs.velocityRpm = sim.getAngularVelocityRPM();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setDutyCycle(double dutyCycle) {
    appliedVolts = MathUtil.clamp(dutyCycle, -1.0, 1.0) * 12.0;
  }

  @Override
  public void stop() {
    setDutyCycle(0.0);
  }
}
