package frc.robot.subsystems.drive.sheriff_scanner;

import org.duewestrobotics.utils.CowboyUtils;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.TimestampedDoubleArray;
import org.wpilib.util.WPIUtilJNI;

import frc.robot.subsystems.drive.constants.AlphaConstants;
import frc.robot.subsystems.drive.constants.TunerConstants;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;
import java.util.function.Supplier;

public class LidarRealIO implements LidarIO {

  private List<Obstacle> obstacles = List.of();
  private final DoubleArraySubscriber lidarSub;
  private final ObstacleTracker obstacleTracker = new ObstacleTracker();
  private final ObstacleAvoidance avoidanceFilter = new ObstacleAvoidance(
      LidarConstants.AVOID_ROBOT_RADIUS_M,
      LidarConstants.AVOID_MARGIN_M,
      LidarConstants.AVOID_HORIZON_S,
      LidarConstants.AVOID_LATERAL_MAX_MPS,
      CowboyUtils.isCompBotMode()
          ? TunerConstants.kSpeedAt12Volts.magnitude()
          : AlphaConstants.MAX_SPEED_METERS_PER_SEC);

  Function<Double, Pose2d> odometrySampler;
  Supplier<ChassisVelocities> chassisVelocitiesSupplier;

  public LidarRealIO(Function<Double, Pose2d> odometrySampler, Supplier<ChassisVelocities> chassisVelocitiesSupplier) {
    this.odometrySampler = odometrySampler;
    this.chassisVelocitiesSupplier = chassisVelocitiesSupplier;
    NetworkTableInstance inst = NetworkTableInstance.getDefault();
    NetworkTable table = inst.getTable("LidarProcessor");

    lidarSub = table
        .getDoubleArrayTopic("poses")
        .subscribe(
            new double[0], PubSubOption.KEEP_DUPLICATES, PubSubOption.pollStorage(10));
  }

  public ChassisVelocities filter(ChassisVelocities originalSpeeds, Pose2d currentPose) {
    return avoidanceFilter.filter(originalSpeeds, null, obstacles);
  }

  @Override
  public void updateObstacles() {
    for (TimestampedDoubleArray scan : lidarSub.readQueue()) {

      double currentTimeStamp = scan.timestamp / 1e6; // convert to seconds
      double scanTimestamp = scan.value[0];

      // System.out.println("TimestampedDoubleArray TS: " + currentTimeStamp + "\t
      // Scan Time: " + scanTimestamp
      // + "\t Delta: " + (currentTimeStamp - scanTimestamp));

      Pose2d robotAtScan = odometrySampler.apply(scanTimestamp);
      if (robotAtScan == null)
        return;

      List<Translation2d> detections = new ArrayList<>();

      int raw = 0;
      // Filter out any detections that are outside the field boundaries
      for (int i = 1; i + 2 < scan.value.length; i += 3) {
        raw++;
        Translation2d local = new Translation2d(scan.value[i], scan.value[i + 1]);
        Translation2d field = robotAtScan.getTranslation().plus(local.rotateBy(robotAtScan.getRotation()));
        boolean onField = field.getX() > LidarConstants.FIELD_EDGE_MARGIN_M
            && field.getX() < LidarConstants.FIELD_LENGTH_M -
                LidarConstants.FIELD_EDGE_MARGIN_M
            && field.getY() > LidarConstants.FIELD_EDGE_MARGIN_M
            && field.getY() < LidarConstants.FIELD_WIDTH_M -
                LidarConstants.FIELD_EDGE_MARGIN_M;
        if (onField)
          detections.add(field);
      }
      obstacleTracker.update(detections, scanTimestamp, chassisVelocitiesSupplier.get());

      Logger.recordOutput("Avoidance/RawDetections", raw);
      Logger.recordOutput("Avoidance/DetectionsKept", detections.size());
      Logger.recordOutput("Avoidance/ScanAge", currentTimeStamp - scanTimestamp);
    }
    obstacles = obstacleTracker.getObstacles(
        WPIUtilJNI.now() * 1e-6, LidarConstants.OBSTACLE_HALF, chassisVelocitiesSupplier.get());
    Logger.recordOutput("Avoidance/ObstacleCount", obstacles.size());
    Logger.recordOutput(
        "Avoidance/Obstacles",
        obstacles.stream()
            .map(o -> new Pose2d(o.center(), new Rotation2d()))
            .toArray(Pose2d[]::new));
  }
}
