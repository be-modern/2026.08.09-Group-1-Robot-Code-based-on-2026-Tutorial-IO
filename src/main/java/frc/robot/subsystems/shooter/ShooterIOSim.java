// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import frc.robot.Constants.ShooterConstants;

/**
 * Physics-simulated shooter flywheel: a {@link FlywheelSim} driven by a single NEO. Closed-loop
 * velocity is emulated with a kS/kV feedforward + PID producing a voltage, so the same {@link
 * Shooter} logic runs identically on the real robot and in the simulator.
 */
public class ShooterIOSim implements ShooterIO {
  private static final double LOOP_PERIOD_SEC = 0.02;
  private static final double SIM_MOI = 0.002; // kg*m^2, tuned for a plausible flywheel feel

  private final FlywheelSim sim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(DCMotor.getNEO(1), SIM_MOI, 1.0), DCMotor.getNEO(1));

  private final PIDController pid =
      new PIDController(ShooterConstants.kP, ShooterConstants.kI, ShooterConstants.kD);

  private double kS = ShooterConstants.kS;
  private double kV = ShooterConstants.kV;

  private boolean closedLoop = false;
  private double setpointRpm = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    if (closedLoop) {
      double feedforward = setpointRpm <= 0.0 ? 0.0 : kS + kV * setpointRpm;
      appliedVolts = feedforward + pid.calculate(sim.getAngularVelocityRPM(), setpointRpm);
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);

    sim.setInputVoltage(appliedVolts);
    sim.update(LOOP_PERIOD_SEC);

    inputs.velocityRpm = sim.getAngularVelocityRPM();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = sim.getCurrentDrawAmps();
  }

  @Override
  public void setVelocity(double rpm) {
    closedLoop = true;
    setpointRpm = rpm;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    pid.setPID(kP, kI, kD);
    this.kS = kS;
    this.kV = kV;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}
