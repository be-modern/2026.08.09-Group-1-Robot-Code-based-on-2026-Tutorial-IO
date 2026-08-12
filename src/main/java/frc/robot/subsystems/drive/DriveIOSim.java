// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DriveConstants;

/**
 * Physics-simulated drivetrain: one {@link DCMotorSim} per side (two NEOs each). Closed-loop
 * velocity is emulated with a {@link SimpleMotorFeedforward} (kS/kV/kA) + PID producing a voltage,
 * so the same {@link Drive} logic runs identically on the real robot and in the simulator.
 */
public class DriveIOSim implements DriveIO {
  private static final double LOOP_PERIOD_SEC = 0.02;
  private static final double WHEEL_RADIUS_METERS = DriveConstants.WHEEL_RADIUS.in(Meters);
  private static final double SIM_MOI = 0.025; // kg*m^2, tuned for a plausible KitBot feel

  private final DCMotorSim leftSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(DCMotor.getNEO(2), SIM_MOI, DriveConstants.GEAR_RATIO),
          DCMotor.getNEO(2));
  private final DCMotorSim rightSim =
      new DCMotorSim(
          LinearSystemId.createDCMotorSystem(DCMotor.getNEO(2), SIM_MOI, DriveConstants.GEAR_RATIO),
          DCMotor.getNEO(2));

  private SimpleMotorFeedforward feedforward =
      new SimpleMotorFeedforward(DriveConstants.kS, DriveConstants.kV, DriveConstants.kA);
  private final PIDController leftPid =
      new PIDController(DriveConstants.kP, DriveConstants.kI, DriveConstants.kD);
  private final PIDController rightPid =
      new PIDController(DriveConstants.kP, DriveConstants.kI, DriveConstants.kD);

  private boolean closedLoop = false;
  private double leftSetpointMps = 0.0;
  private double rightSetpointMps = 0.0;
  private double leftVolts = 0.0;
  private double rightVolts = 0.0;

  @Override
  public void updateInputs(DriveIOInputs inputs) {
    if (closedLoop) {
      leftVolts =
          feedforward.calculate(leftSetpointMps) + leftPid.calculate(mps(leftSim), leftSetpointMps);
      rightVolts =
          feedforward.calculate(rightSetpointMps)
              + rightPid.calculate(mps(rightSim), rightSetpointMps);
    }

    SmartDashboard.putNumber("LeftVolts",leftVolts);
    SmartDashboard.putNumber("RightVolts",rightVolts);

    leftVolts = MathUtil.clamp(leftVolts*1.75, -12.0, 12.0);
    rightVolts = MathUtil.clamp(rightVolts*1.75, -12.0, 12.0);

    leftSim.setInputVoltage(leftVolts);
    rightSim.setInputVoltage(rightVolts);
    leftSim.update(LOOP_PERIOD_SEC);
    rightSim.update(LOOP_PERIOD_SEC);

    inputs.leftPositionMeters = leftSim.getAngularPositionRad() * WHEEL_RADIUS_METERS;
    inputs.leftVelocityMetersPerSec = mps(leftSim);
    inputs.leftAppliedVolts = leftVolts;
    inputs.leftCurrentAmps = leftSim.getCurrentDrawAmps();

    inputs.rightPositionMeters = rightSim.getAngularPositionRad() * WHEEL_RADIUS_METERS;
    inputs.rightVelocityMetersPerSec = mps(rightSim);
    inputs.rightAppliedVolts = rightVolts;
    inputs.rightCurrentAmps = rightSim.getCurrentDrawAmps();
  }

  private static double mps(DCMotorSim sim) {
    return sim.getAngularVelocityRPM() * 2.0 * Math.PI / 60.0 * WHEEL_RADIUS_METERS;
  }

  @Override
  public void setVelocity(double leftMetersPerSec, double rightMetersPerSec) {
    closedLoop = true;
    leftSetpointMps = leftMetersPerSec;
    rightSetpointMps = rightMetersPerSec;
  }

  @Override
  public void setVoltage(double leftVoltsIn, double rightVoltsIn) {
    closedLoop = false;
    leftVolts = leftVoltsIn;
    rightVolts = rightVoltsIn;
  }

  @Override
  public void setGains(double kP, double kI, double kD, double kS, double kV, double kA) {
    leftPid.setPID(kP, kI, kD);
    rightPid.setPID(kP, kI, kD);
    feedforward = new SimpleMotorFeedforward(kS, kV, kA);
  }

  @Override
  public void setBrakeMode(boolean brake) {
    // No physical effect in simulation.
  }

  @Override
  public void stop() {
    setVoltage(0.0, 0.0);
  }
}
