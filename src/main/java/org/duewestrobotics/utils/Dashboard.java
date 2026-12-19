package org.duewestrobotics.utils;

import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.DriverStationErrors;

/**
 * This class is used ONLY for miscellaneous values that should be added to the Elastic driver
 * dashboard.
 */
public class Dashboard {
  private static void controllerStatus() {
    String port0Name = DriverStation.getGamepad(0).getName();
    String port1Name = DriverStation.getGamepad(1).getName();

    boolean isOrderCorrect = port0Name.contains("Xbox") && port1Name.contains("Gamepad");
    Logger.recordOutput("Controller Status", isOrderCorrect);

    if (!isOrderCorrect) {
      DriverStationErrors.reportWarning("CHECK JOYSTICKS: Driver and Operator might be swapped!", false);
    }
  }

  /** This should get called from Robot.java in the main robot periodic */
  public static void periodic() {
    controllerStatus();
  }
}
