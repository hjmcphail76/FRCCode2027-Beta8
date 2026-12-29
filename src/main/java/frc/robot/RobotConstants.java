// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import java.net.NetworkInterface;
import java.net.SocketException;
import java.util.Collections;
import java.util.HexFormat;
import java.util.Set;

public final class RobotConstants {
  // Change the value of "simMode" to switch between "sim" and
  // "replay" (log replay
  // from a file).

  public static final int DRIVER_CONTROLLER_DS_PORT = 0;
    public static final int OPERATOR_CONTROLLER_DS_PORT = 0;


  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Robot {
    COMP,
    ALPHA,
    TEST_BOARD
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public final class ScoringConstants {}

  private static final Set<String> ALPHA_MACS = Set.of("00:80:2F:XX:XX:XX");
  private static final Set<String> COMP_MACS = Set.of("00:80:2F:YY:YY:YY");
  private static final Set<String> TEST_BOARD_MACS = Set.of("00:80:2F:ZZ:ZZ:ZZ");

  public static final Robot robot = Robot.TEST_BOARD;

  /**
   * Detects the robot type based on the MAC address of the network interface. If the robot is not
   * running on a real robot, it defaults to COMP. If the MAC address is not recognized, it also
   * defaults to COMP and reports an error.
   *
   * @return The detected robot type (ALPHA or COMP).
   */
  private static Robot detectRobot() {
    if (!RobotBase.isReal()) return Robot.COMP;
    try {
      for (var nic : Collections.list(NetworkInterface.getNetworkInterfaces())) {
        byte[] mac = nic.getHardwareAddress();
        if (mac == null) continue;
        String s = HexFormat.ofDelimiter(":").withUpperCase().formatHex(mac);
        if (ALPHA_MACS.contains(s)) return Robot.ALPHA;
        if (COMP_MACS.contains(s)) return Robot.COMP;
        if (TEST_BOARD_MACS.contains(s)) return Robot.TEST_BOARD;
      }
    } catch (SocketException e) {
      e.printStackTrace();
    }
    DriverStationErrors.reportError("Unknown MAC, defaulting to COMP", false);
    return Robot.COMP;
  }
}
