package frc.robot;

import org.wpilib.math.geometry.Pose2d;

import java.util.Queue;
import java.util.concurrent.LinkedBlockingQueue;

import org.duewest.utils.TimestampedPose;
import org.littletonrobotics.junction.AutoLogOutput;

/**
 * Used to manage global robot state and settings that are not specific to any one subsystem.
 * It is used to manage the robot's pose, as well as global management of odometry queues 
 *
 */
public class CowboyManager {
  public static boolean isObstacleAvoidanceEnabled = false;
  public static boolean isAntiTippingEnabled = false;


  public static Pose2d robotPose = new Pose2d();
  @AutoLogOutput public static boolean isQuestNavPoseReset = false;

  @AutoLogOutput
  private static final Queue<TimestampedPose> questMeasurements = new LinkedBlockingQueue<>(20);

  private static final Queue<TimestampedPose> aprilTagCameraMeasurements =
      new LinkedBlockingQueue<>(20);

  public static Queue<TimestampedPose> getQuestMeasurments() {
    return questMeasurements;
  }

  public static void offerQuestMeasurement(TimestampedPose observation) {
    questMeasurements.offer(observation);
  }

  public static Queue<TimestampedPose> getAprilTagCameraMeasurments() {
    return aprilTagCameraMeasurements;
  }

  public static void offerAprilTagCameraMeasurement(TimestampedPose observation) {
    aprilTagCameraMeasurements.offer(observation);
  }
}
