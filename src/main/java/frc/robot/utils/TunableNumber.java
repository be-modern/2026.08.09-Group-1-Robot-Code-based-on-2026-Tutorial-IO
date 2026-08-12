// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils;

import frc.robot.Constants;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number that can be tuned live from the dashboard. Backed by AdvantageKit's {@link
 * LoggedNetworkNumber} so every value is logged and deterministically replayed.
 *
 * <p>When {@link Constants#TUNING} is false, the dashboard value is ignored and the compiled-in
 * default is always returned, so competition code is not affected by stray dashboard edits.
 */
public class TunableNumber {
  private static final String TABLE_KEY = "Tuning";

  private final LoggedNetworkNumber networkNumber;
  private double defaultValue;
  private double lastHasChangedValue;

  /**
   * @param dashboardKey key shown under the {@code Tuning} table on NetworkTables
   */
  public TunableNumber(String dashboardKey) {
    this(dashboardKey, 0.0);
  }

  /**
   * @param dashboardKey key shown under the {@code Tuning} table on NetworkTables
   * @param defaultValue value used as the default and whenever tuning is disabled
   */
  public TunableNumber(String dashboardKey, double defaultValue) {
    this.defaultValue = defaultValue;
    this.lastHasChangedValue = defaultValue;
    this.networkNumber = new LoggedNetworkNumber(TABLE_KEY + "/" + dashboardKey, defaultValue);
  }

  public double getDefault() {
    return defaultValue;
  }

  public void setDefault(double defaultValue) {
    this.defaultValue = defaultValue;
    networkNumber.setDefault(defaultValue);
  }

  /** Current value: the dashboard value while tuning, otherwise the compiled-in default. */
  public double get() {
    return Constants.TUNING ? networkNumber.get() : defaultValue;
  }

  /** True if the value changed since the last call (useful for reconfiguring gains on edit). */
  public boolean hasChanged() {
    double currentValue = get();
    if (currentValue != lastHasChangedValue) {
      lastHasChangedValue = currentValue;
      return true;
    }
    return false;
  }
}
