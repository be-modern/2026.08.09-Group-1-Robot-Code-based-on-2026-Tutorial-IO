// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import frc.robot.utils.TunableNumber;
import org.littletonrobotics.junction.Logger;

/**
 * Differential drivetrain subsystem. Holds a {@link DriveIO} (real hardware or simulation) and the
 * AutoLogged inputs, exposes arcade driving in physical units, and tracks pose with wheel odometry.
 *
 * <p>Heading is derived from the wheel positions alone (no gyro), so the estimate drifts on wheel
 * slip; add a Pigeon2/NavX for competition-grade odometry. Contains no vendor code — swapping
 * SparkMax/TalonFX/VictorSPX/Sim happens entirely in {@code RobotContainer}.
 */
public class Drive extends SubsystemBase {
  private static final double TRACK_WIDTH_METERS = DriveConstants.TRACK_WIDTH.in(Meters);

  private final DriveIO io;
  private final DriveIOInputsAutoLogged inputs = new DriveIOInputsAutoLogged();

  private final DifferentialDriveKinematics kinematics =
      new DifferentialDriveKinematics(TRACK_WIDTH_METERS);
  private final DifferentialDriveOdometry odometry =
      new DifferentialDriveOdometry(new Rotation2d(), 0.0, 0.0);

  public Drive(DriveIO io) {
    this.io = io;
    io.setBrakeMode(Gains.brake.get() > 0.5);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive", inputs);

    Pose2d pose =
        odometry.update(wheelHeading(), inputs.leftPositionMeters, inputs.rightPositionMeters);
    Logger.recordOutput("Drive/Pose", pose);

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
    if (Constants.TUNING && Gains.brake.hasChanged()) {
      io.setBrakeMode(Gains.brake.get() > 0.5);
    }
  }

  /** Wheel-only heading estimate: (rightDistance - leftDistance) / trackWidth. */
  private Rotation2d wheelHeading() {
    return new Rotation2d(
        (inputs.rightPositionMeters - inputs.leftPositionMeters) / TRACK_WIDTH_METERS);
  }

  /** Drive arcade style: a forward/back speed plus a turn rate. */
  public void setArcadeSpeed(LinearVelocity forwardSpeed, AngularVelocity turnRate) {
    DifferentialDriveWheelSpeeds wheelSpeeds =
        kinematics.toWheelSpeeds(
            new ChassisSpeeds(
                forwardSpeed.in(MetersPerSecond), 0.0, turnRate.in(RadiansPerSecond)));
    wheelSpeeds.desaturate(DriveConstants.MAX_LINEAR_SPEED.in(MetersPerSecond));
    io.setVelocity(wheelSpeeds.leftMetersPerSecond, wheelSpeeds.rightMetersPerSecond);
    // io.setVoltage(12*, TRACK_WIDTH_METERS);;
  }

  public void stop() {
    io.stop();
  }

  /** Current estimated field pose. */
  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  /** Reset the odometry pose (e.g. at the start of autonomous). */
  public void resetPose(Pose2d pose) {
    odometry.resetPosition(
        wheelHeading(), inputs.leftPositionMeters, inputs.rightPositionMeters, pose);
  }

  public void setBrakeMode(boolean isBrake){
    io.setBrakeMode(isBrake);
  }
  /**
   * Live-tunable velocity gains and idle mode, editable from the dashboard when TUNING is on.
   * {@code brake} is a 0/1 toggle (1 = brake).
   */
  public static final class Gains {
    private Gains() {}

    public static final TunableNumber kP = new TunableNumber("Drive/kP", DriveConstants.kP);
    public static final TunableNumber kI = new TunableNumber("Drive/kI", DriveConstants.kI);
    public static final TunableNumber kD = new TunableNumber("Drive/kD", DriveConstants.kD);
    public static final TunableNumber kS = new TunableNumber("Drive/kS", DriveConstants.kS);
    public static final TunableNumber kV = new TunableNumber("Drive/kV", DriveConstants.kV);
    public static final TunableNumber kA = new TunableNumber("Drive/kA", DriveConstants.kA);
    public static final TunableNumber brake = new TunableNumber("Drive/Brake", 1.0);
  }
}
