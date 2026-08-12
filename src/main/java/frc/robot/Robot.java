// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * AdvantageKit {@link LoggedRobot}. On top of the normal command scheduler it starts the AK {@link
 * Logger}, which records every subsystem's IO inputs so matches can be replayed and tuned offline.\[]
 */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;
  private final RobotContainer robotContainer;

  public Robot() {
    // Metadata shown in AdvantageScope.
    Logger.recordMetadata("ProjectName", "2026-Tutorial");
    Logger.recordMetadata("Team", "9991");

    if (isReal()) {
      // On the real robot: save a log to a USB stick and publish live to NetworkTables.
      Logger.addDataReceiver(new WPILOGWriter());
      Logger.addDataReceiver(new NT4Publisher());
    } else {
      // In simulation: just publish to NetworkTables (AdvantageScope / dashboard).
      Logger.addDataReceiver(new NT4Publisher());
    }

    // Start logging. Do this before creating subsystems so their IO is captured.
    Logger.start();

    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    robotContainer.setBrakeMode(false);
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {
    robotContainer.setBrakeMode(true);
  }

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      autonomousCommand.schedule();
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {}

  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
