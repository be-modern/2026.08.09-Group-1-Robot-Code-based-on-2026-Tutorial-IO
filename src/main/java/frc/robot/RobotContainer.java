// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommand;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.OuttakeCommand;
import frc.robot.commands.ShootCommand;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveIOSparkMax;
import frc.robot.subsystems.drive.DriveIOTalonFX;
import frc.robot.subsystems.drive.DriveIOVictorSPX;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.hopper.HopperIOSim;
import frc.robot.subsystems.hopper.HopperIOSparkMax;
import frc.robot.subsystems.hopper.HopperIOVictorSPX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOSparkMax;
import frc.robot.subsystems.intake.IntakeIOVictorSPX;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOSparkMax;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;

/**
 * Wires the KitBot subsystems to the driver controller and defines autonomous.
 *
 * <p>This is the IO branch: each subsystem is constructed with a {@code ...IO} implementation
 * chosen here. On the real robot we use the SparkMax IOs; in simulation we use the Sim IOs. To run
 * different hardware, swap the constructed IO (for example {@code new DriveIOTalonFX()} or {@code
 * new DriveIOVictorSPX()}) — nothing else changes.
 */
public class RobotContainer {
  private final Drive drivetrain;
  private final Intake intake;
  private final Hopper hopper;
  private final Shooter shooter;

  private final CommandXboxController driver = new CommandXboxController(0);

  public RobotContainer() {
    if (RobotBase.isSimulation()) {
      drivetrain = new Drive(new DriveIOSim());
      intake = new Intake(new IntakeIOSim());
      hopper = new Hopper(new HopperIOSim());
      shooter = new Shooter(new ShooterIOSim());
    } else {
      // Default hardware: SparkMax. Swap in DriveIOTalonFX / DriveIOVictorSPX etc. as needed.
      drivetrain = new Drive(new DriveIOVictorSPX());
      intake = new Intake(new IntakeIOVictorSPX());
      hopper = new Hopper(new HopperIOVictorSPX());
      shooter = new Shooter(new ShooterIOTalonFX());  
    }

    drivetrain.setDefaultCommand(
        new DriveCommand(
            drivetrain,
            // Up on the stick is negative, so negate for intuitive forward.
            () -> -driver.getLeftY(),
            () -> -driver.getRightX()));
    configureBindings();
  }

  private void configureBindings() {
    // Hold right bumper: intake FUEL and gently index it up.
    driver.rightBumper().whileTrue(new IntakeCommand(intake));

    // Hold left bumper: spit FUEL back out / unjam.
    driver.leftBumper().whileTrue(new OuttakeCommand(intake));

    // Hold right trigger: spin up and shoot.
    driver.x().whileTrue(new ShootCommand(shooter, hopper));
  }


  public void setBrakeMode(boolean isBrake){
    drivetrain.setBrakeMode(isBrake);
  } 
  /** Simple auton: fire the preloaded FUEL, then drive forward to leave the starting zone. */
  public Command getAutonomousCommand() {
    Command shoot = new ShootCommand(shooter, hopper).withTimeout(5.5);
    Command turn = turnLeft45();
    Command leave = driveForwardFor(MetersPerSecond.of( 1.5), 0.0);
    return shoot.andThen(leave).andThen(turn).finallyDo(drivetrain::stop);
  }

  private Command driveForwardFor(LinearVelocity speed, double seconds) {
    return Commands.run(
            () -> drivetrain.setArcadeSpeed(speed, RadiansPerSecond.of(0.0)), drivetrain)
        .withTimeout(seconds);
  }

  // 在 RobotContainer 类中添加此方法
  private Command turnLeft45() {
    // 左转：设置零线速度，正角速度（逆时针），持续时间 = (π/4) / 角速度
    // 这里以 π rad/s (180°/s) 为例，持续 0.25 秒达到 45°
    return Commands.run(
            () -> drivetrain.setArcadeSpeed(
                MetersPerSecond.of(0.0),
                RadiansPerSecond.of(Math.PI)),  // 180°/s
            drivetrain)
        .withTimeout(1.0);
  }
}
