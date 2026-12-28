package frc.robot.subsystems.drive.sheriff_scanner;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.system.Timer;

import frc.robot.Tuning;

import java.util.Random;
import java.util.function.Function;
import java.util.function.Supplier;

/**
 * Stands in for the SheriffScanner on the Orange Pi. It publishes fake scans to the same
 * NetworkTables topic in the same format, then lets LidarRealIO consume them, so the parsing,
 * field filtering and tracking code under test is exactly what runs on the robot.
 *
 * <p>The target is set in field coordinates under /Tuning/SimLidar.
 * 
 * 
 * (Fully AI)
 */
public class LidarSimIO extends LidarRealIO {
  private static final double SCAN_PERIOD_S = 0.1; // RPLidar C1 spins at about 10 Hz
  private static final double MAX_RANGE_M = 8.0; // matches max_scan_distance_mm on the Pi

  private final DoubleArrayPublisher posePub =
      NetworkTableInstance.getDefault()
          .getTable("LidarProcessor")
          .getDoubleArrayTopic("poses")
          .publish(PubSubOption.KEEP_DUPLICATES);

  private final Random random = new Random();
  private double lastScanTime = 0.0;

  public LidarSimIO(
      Function<Double, Pose2d> odometrySampler,
      Supplier<ChassisVelocities> chassisVelocitiesSupplier) {
    super(odometrySampler, chassisVelocitiesSupplier);
  }

  @Override
  public void updateObstacles() {
    double now = Timer.getTimestamp(); // same clock as the sim odometry samples
    if (now - lastScanTime >= SCAN_PERIOD_S) {
      lastScanTime = now;
      publishScan(now);
    }
    super.updateObstacles();
  }

  private void publishScan(double timestamp) {
    Translation2d target =
        new Translation2d(Tuning.simLidarTargetX.get(), Tuning.simLidarTargetY.get());
    Logger.recordOutput("SimLidar/TargetTruth", new Pose2d(target, new Rotation2d()));

    // Field frame -> robot frame (x forward, y left), as the Pi reports it
    Pose2d robot = odometrySampler.apply(timestamp);
    Translation2d local =
        new Pose2d(target, new Rotation2d()).relativeTo(robot).getTranslation();

    boolean visible = Tuning.simLidarEnabled.get() && local.getNorm() < MAX_RANGE_M;
    Logger.recordOutput("SimLidar/TargetVisible", visible);

    if (!visible) {
      posePub.set(new double[] {timestamp}); // a scan that found nothing
      return;
    }

    double noise = Tuning.simLidarNoiseMeters.get();
    posePub.set(
        new double[] {
          timestamp,
          local.getX() + random.nextGaussian() * noise,
          local.getY() + random.nextGaussian() * noise,
          0.0 // rotation placeholder
        });
  }
}
