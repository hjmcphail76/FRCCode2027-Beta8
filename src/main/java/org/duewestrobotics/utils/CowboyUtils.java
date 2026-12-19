package org.duewestrobotics.utils;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.RobotMode;

import frc.robot.RobotConstants;

public class CowboyUtils {
    

  public static boolean isRedAlliance() {
    return MatchState.getAlliance().isPresent()
        ? (MatchState.getAlliance().get() == Alliance.RED)
        : (false);
  }

  public static boolean isBlueAlliance() {
    return MatchState.getAlliance().isPresent()
        ? (MatchState.getAlliance().get() == Alliance.BLUE)
        : (false);
  }

  public static boolean isFMSAttached() {
    return RobotState.isFMSAttached();
  }

  /**
   * Returns true if the robot is running in simulation and is connected to the FMS. This is used to
   * determine if the robot is running in a competition simulation.
   */
  public static boolean isCompBotMode() {
    return RobotConstants.robot.equals(RobotConstants.Robot.COMP);
  }

  public static boolean isSim() {
    return RobotBase.isSimulation();
  }

  public static RobotMode getRobotState() {
    return RobotState.getRobotMode();
  }

  public static Rotation2d getAngleToPose(Pose2d pose1, Pose2d pose2) {
    double dx = pose1.getX() - pose2.getX();
    double dy = pose1.getY() - pose2.getY();

    return new Rotation2d(Units.degreesToRadians(Math.atan2(dy, dx)));
  }
}
