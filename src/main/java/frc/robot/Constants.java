// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;

/**
 * Central store of constant values for the 2026 REBUILT KitBot (team 6941).
 *
 * <p>This is the MAIN branch: values live here as plain {@code static final} constants. The IO
 * branch promotes the tunable ones to {@code TunableNumber}s so they can be adjusted live.
 */
public final class Constants {
  private Constants() {}

  /** When true, subsystems publish/pull live-tunable values from NetworkTables. */
  public static final boolean TUNING = true;

  /** CAN bus device IDs. The KitBot has 6 motors: 4 drivetrain + 2 FUEL (shooter + hopper). */
  public static final class CANId {
    private CANId() {}

    public static final int DRIVE_LEFT_LEADER = 3;
    public static final int DRIVE_LEFT_FOLLOWER = 2;
    public static final int DRIVE_RIGHT_LEADER = 1;
    public static final int DRIVE_RIGHT_FOLLOWER = 4;

    public static final int INTAKE = 5;
    public static final int HOPPER = 6;
    public static final int SHOOTER = 7;
  }

  /** Differential (tank) drivetrain constants. */
  public static final class DriveConstants {
    private DriveConstants() {}

    /** Distance between the left and right wheel contact patches. */
    public static final Distance TRACK_WIDTH = Inches.of(21.58);

    public static final Distance WHEEL_RADIUS = Inches.of(3.0);
    public static final Distance WHEEL_CIRCUMFERENCE = WHEEL_RADIUS.times(2.0 * Math.PI);

    /** Motor rotations per one wheel rotation (KitBot ToughBox). */
    public static final double GEAR_RATIO = 8.45;

    public static final int CURRENT_LIMIT_AMPS = 60;

    /** Teleop speed caps applied to the arcade joystick inputs. */
    public static final LinearVelocity MAX_LINEAR_SPEED = MetersPerSecond.of(3.5);

    public static final AngularVelocity MAX_ANGULAR_SPEED = RadiansPerSecond.of(6.0);

    // Velocity closed-loop PID gains (velocity error in m/s -> motor output).
    public static final double kP = 0.1;
    public static final double kI = 0.0;
    public static final double kD = 0.0;

    // Feedforward gains, in volts. kS = static, kV = volts per (m/s), kA = volts per (m/s^2).
    // Placeholders — tune on the real robot (SysId). Units differ per controller, so re-tune
    // when switching SparkMax (m/s) vs TalonFX (wheel rot/s).
    public static final double kS = 0.15;
    public static final double kV = 2.4;
    public static final double kA = 0.0;
  }

  /** Intake roller: pulls FUEL into the robot. */
  public static final class IntakeConstants {
    private IntakeConstants() {}

    public static final boolean INVERTED = false;
    public static final int CURRENT_LIMIT_AMPS = 40;

    public static final double INTAKE_DUTY_CYCLE = 1.0;
    public static final double EJECT_DUTY_CYCLE = -0.8;
  }

  /** Hopper / conveyor: indexes FUEL and feeds it up into the shooter. */
  public static final class HopperConstants {
    private HopperConstants() {}

    public static final boolean INVERTED = false;
    public static final int CURRENT_LIMIT_AMPS = 40;

    public static final double INDEX_DUTY_CYCLE = 0.5;
    public static final double FEED_DUTY_CYCLE = 0.9;
    public static final double REVERSE_DUTY_CYCLE = -0.5;
  }

  /** Shooter flywheel: launches FUEL. Controlled to a target velocity. */
  public static final class ShooterConstants {
    private ShooterConstants() {}

    public static final boolean INVERTED = false;
    public static final int CURRENT_LIMIT_AMPS = 60;

    /** Target flywheel speed for a normal shot, in motor RPM. */
    public static final double SHOOT_RPM = 5000.0;

    /** How close (RPM) the flywheel must be to its target before we feed FUEL. */
    public static final double TOLERANCE_RPM = 150.0;//150

    public static final double kP = 0.0006;//0.0005
    public static final double kI = 0.0;
    public static final double kD = 0.00004;

    // Feedforward gains, in volts. kS = static, kV = volts per RPM, kA = volts per (RPM/s).
    // Placeholders — tune on the real robot (SysId).
    public static final double kS = 0.24;
    public static final double kV = 0.00175;//0.00211
    public static final double kA = 0.0;
  }
}
