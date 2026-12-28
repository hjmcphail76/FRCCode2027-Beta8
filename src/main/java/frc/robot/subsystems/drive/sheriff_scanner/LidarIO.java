package frc.robot.subsystems.drive.sheriff_scanner;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import java.util.List;

public interface LidarIO {
  default List<Pose2d> getTrackedTargets() {
    return List.of();
  }

  default void updateObstacles() {
  }

  default ChassisVelocities filter(ChassisVelocities robotRelVelocities, Pose2d currentPose) {
    return new ChassisVelocities();
  }
}
