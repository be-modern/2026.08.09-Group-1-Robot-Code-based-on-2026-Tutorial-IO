// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.utils.TunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Shooter flywheel subsystem. Holds a {@link ShooterIO} (real hardware or simulation) and the
 * AutoLogged inputs, and spins the flywheel to a target velocity in motor RPM. It contains no
 * vendor code: swapping SparkMax/TalonFX/VictorSPX/Sim happens entirely in {@code RobotContainer}.
 */
public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  private double targetRpm = 0.0;

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    if (Constants.TUNING
        && (Gains.kP.hasChanged()
            || Gains.kI.hasChanged()
            || Gains.kD.hasChanged()
            || Gains.kS.hasChanged()
            || Gains.kV.hasChanged()
            || Gains.kA.hasChanged())) {
      io.setGains(
          Gains.kP.get(),
          Gains.kI.get(),
          Gains.kD.get(),
          Gains.kS.get(),
          Gains.kV.get(),
          Gains.kA.get());
    }
  }

  /** Spin the flywheel up to the tunable target speed. */
  public void spinUp() {
    setTargetRpm(Gains.targetRpm.get());
  }

  /** Command the flywheel to a target velocity, in motor RPM. */
  public void setTargetRpm(double rpm) {
    targetRpm = rpm;
    io.setVelocity(rpm);
  }

  public void stop() {
    targetRpm = 0.0;
    io.stop();
  }

  /** True once the flywheel is spun up and within tolerance of its target. */
  public boolean atSpeed() {
    return targetRpm > 0.0
        && Math.abs(inputs.velocityRpm - targetRpm) <= ShooterConstants.TOLERANCE_RPM;
  }

  /**
   * Live-tunable target speed and velocity gains, editable from the dashboard when TUNING is on.
   */
  public static final class Gains {
    private Gains() {}

    public static final TunableNumber targetRpm =
        new TunableNumber("Shooter/TargetRpm", ShooterConstants.SHOOT_RPM);
    public static final TunableNumber kP = new TunableNumber("Shooter/kP", ShooterConstants.kP);
    public static final TunableNumber kI = new TunableNumber("Shooter/kI", ShooterConstants.kI);
    public static final TunableNumber kD = new TunableNumber("Shooter/kD", ShooterConstants.kD);
    public static final TunableNumber kS = new TunableNumber("Shooter/kS", ShooterConstants.kS);
    public static final TunableNumber kV = new TunableNumber("Shooter/kV", ShooterConstants.kV);
    public static final TunableNumber kA = new TunableNumber("Shooter/kA", ShooterConstants.kA);
  }
}
