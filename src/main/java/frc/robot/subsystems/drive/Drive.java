// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

import bline.commands.FollowPathV2;
import bline.following.DriveType;

import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.robot.RobotConstants;
import frc.robot.RobotConstants.Mode;
import frc.robot.CowboyManager;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.TunerConstants;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOInputsAutoLogged;
import frc.robot.subsystems.drive.module.Module;
import frc.robot.subsystems.drive.module.ModuleIO;
import frc.robot.subsystems.sheriff_scanner.LidarIO;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;

import org.duewestrobotics.utils.TimestampedPose;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final LidarIO lidarIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert = new Alert("gyro-disconnect",
      "Disconnected gyro, using kinematics as fallback.", Level.HIGH);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(getModuleTranslations());
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
          new SwerveModulePosition(),
          new SwerveModulePosition(),
          new SwerveModulePosition(),
          new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator = new SwerveDrivePoseEstimator(kinematics, rawGyroRotation,
      lastModulePositions, Pose2d.ZERO);

  private final FollowPathV2.Builder bLinePathBuilder;

  public enum DriveState {
    DISABLED,
    IDLE,
    TELEOP_REGULAR,
    TELEOP_ROTATION_OVERRIDE,
    PID_AUTO_ALIGN
  }

  private DriveState currentState = DriveState.DISABLED;
  private DriveState wantedState = DriveState.DISABLED;

  private Pose2d pidAutoAlignTarget = null; //if set to null, it will break out of autoalign and go back to the previous state

  public Drive(
      GyroIO gyroIO,
      LidarIO lidarIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    this.lidarIO = lidarIO;
    modules[0] = new Module(flModuleIO, 0, TunerConstants.FrontLeft);
    modules[1] = new Module(frModuleIO, 1, TunerConstants.FrontRight);
    modules[2] = new Module(blModuleIO, 2, TunerConstants.BackLeft);
    modules[3] = new Module(brModuleIO, 3, TunerConstants.BackRight);

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    // Configure SysId
    sysId = new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            null,
            null,
            (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
        new SysIdRoutine.Mechanism(
            (voltage) -> runCharacterization(voltage.in(Volts)), null, this));

    bLinePathBuilder = new FollowPathV2.Builder(DriveType.SWERVE, this, this::getPose, this::setPose,
        this::getChassisVelocitiesRobotRelative, this::runChassisVelocitiesBline, new PIDController(10.0, 0.0, 0.0), // Translation
                                                                                                                     // PID
        new PIDController(3.0, 0.0, 0.0), // Rotation PID
        new PIDController(2.0, 0.0, 0.0)).withDefaultShouldFlip(); // Cross-track PID);

    // AdvantageKit logging
    FollowPathV2.setDoubleLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setBooleanLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setPoseLoggingConsumer(p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
    FollowPathV2.setTranslationListLoggingConsumer(
        p -> Logger.recordOutput(p.getFirst(), p.getSecond()));
  }

  public void setWantedState(DriveState state) {
    wantedState = state;
  }

  public DriveState getCurrentState() {
    return currentState;
  }

  @Override
  public void periodic() {
    odometryLock.lock(); // Prevents odometry updates while reading data
    gyroIO.updateInputs(gyroInputs);

    Logger.processInputs("Drive/Gyro", gyroInputs);

    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // Log empty setpoint states when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});

      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    // Update odometry
    double[] sampleTimestamps = modules[0].getOdometryTimestamps(); // All signals are sampled together
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // Read wheel positions and deltas from each module
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] = new SwerveModulePosition(
            modulePositions[moduleIndex].distance
                - lastModulePositions[moduleIndex].distance,
            modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // Update gyro angle
      if (gyroInputs.connected) {
        // Use the real gyro angle
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    updateOdometrySensorMeasurements();
    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && RobotConstants.currentMode != Mode.SIM);

    // Drive state machine

    if (RobotState.isDisabled()) {
      wantedState = DriveState.DISABLED;
    }

    currentState = handleStateTransitions();

    Logger.recordOutput("Drive/CurrentState", currentState);
    Logger.recordOutput("Drive/WantedState", wantedState);

    applyStates();
  }

  private DriveState handleStateTransitions() {
    // no transitions for most (if not all) of these since the drive subsystem has
    // no lower dependencies we have to wait on.
    switch (wantedState) {
      case DriveState.DISABLED -> {
        return DriveState.DISABLED;
      }
      case DriveState.IDLE -> {
        return DriveState.IDLE;
      }
      case DriveState.PID_AUTO_ALIGN -> {
        return DriveState.PID_AUTO_ALIGN;
      }
      case DriveState.TELEOP_REGULAR -> {
        return DriveState.TELEOP_REGULAR;
      }
      case DriveState.TELEOP_ROTATION_OVERRIDE -> {
        return DriveState.TELEOP_ROTATION_OVERRIDE;
      }
    }
    // Unreachable if every WantedState is handled above, but Java requires a return
    return DriveState.DISABLED;
  }

  private void applyStates() {
    switch (currentState) {
      case DISABLED -> {
        runChassisVelocities(DriveConstants.ZERO_CHASSIS_VELOCITIES, false);
      }
      case IDLE -> {
        runChassisVelocities(DriveConstants.ZERO_CHASSIS_VELOCITIES, false);
      }
      case PID_AUTO_ALIGN -> {

      }
      case TELEOP_REGULAR -> {
      }
      case TELEOP_ROTATION_OVERRIDE -> {
      }
    }
  }

  public void setPIDAutoAlignTarget(Pose2d pose) {
    pidAutoAlignTarget = pose;
  }

  public Pose2d getPIDAutoAlignTarget() {
    return pidAutoAlignTarget;
  }

  public FollowPathV2.Builder getBLineBuilder() {
    return bLinePathBuilder;
  }

  private void updateOdometrySensorMeasurements() {

    // PV poses:

    TimestampedPose timestampedPose;
    while ((timestampedPose = CowboyManager.getAprilTagCameraMeasurments().poll()) != null) {
      poseEstimator.addVisionMeasurement(timestampedPose.pose(), timestampedPose.timestamp());
    }
  }

  /**
   * @param speeds Speeds in meters/sec
   */
  public void runChassisVelocities(ChassisVelocities speeds, boolean fieldRelative) {
    // Calculate module setpoints
    ChassisVelocities discreteSpeeds = speeds.discretize(0.02);

    boolean isFlipped = MatchState.getAlliance().isPresent()
        && MatchState.getAlliance().get() == Alliance.RED;

    // if feeding in field reliative, convert to local robot reliative.

    discreteSpeeds = fieldRelative
        ? discreteSpeeds.toRobotRelative(
            isFlipped ? getRotation().plus(Rotation2d.PI) : getRotation())
        : discreteSpeeds;

    SwerveModuleVelocity[] setpointVelocities = kinematics.toSwerveModuleVelocities(discreteSpeeds);

    setpointVelocities = SwerveDriveKinematics.desaturateWheelVelocities(setpointVelocities,
        TunerConstants.kSpeedAt12Volts);

    // Log unoptimized setpoints and setpoint speeds
    Logger.recordOutput("SwerveStates/Setpoints", setpointVelocities);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", discreteSpeeds);

    // Send setpoints to modules
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointVelocities[i]);
    }

    // Log optimized setpoints (runSetpoint mutates each state)
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointVelocities);
  }

  public void runChassisVelocitiesBline(ChassisVelocities speeds) {
    ChassisVelocities out = speeds;
    // if (SheriffState.isObstacleAvoidanceEnabled) {
    // out = avoidanceFilter.filter(speeds, getPose(), obstacles);
    // Logger.recordOutput("Avoidance/DesiredSpeeds", speeds);
    // Logger.recordOutput("Avoidance/OutputSpeeds", out);
    // Logger.recordOutput("Avoidance/ThreatCount",
    // avoidanceFilter.getThreatCount());
    // }
    runChassisVelocities(out, false);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runChassisVelocities(new ChassisVelocities(), false);
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement.
   * The modules will
   * return to their normal orientations the next time a nonzero velocity is
   * requested.
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = getModuleTranslations()[i].getAngle().orElseGet(() -> new Rotation2d());
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /**
   * Returns the module states (turn angles and drive velocities) for all of the
   * modules.
   */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleStates() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getSwerveModuleVelocity();
    }
    return states;
  }

  /**
   * Returns the module positions (turn angles and drive positions) for all of the
   * modules.
   */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisVelocitiesRobotRelative/Measured")
  private ChassisVelocities getChassisVelocitiesRobotRelative() {
    return kinematics.toChassisVelocities(getModuleStates());
  }

  @AutoLogOutput(key = "SwerveChassisVelocities/MeasuredFieldRelative")
  private ChassisVelocities getFieldRelativeChassisVelocities() {
    return getChassisVelocitiesRobotRelative().toFieldRelative(getRotation());
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /**
   * Returns the average velocity of the modules in rotations/sec (Phoenix native
   * units).
   */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Resets the current odometry pose. */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return getMaxLinearSpeedMetersPerSec() / DriveConstants.DRIVE_BASE_RADIUS;
  }

  /** Returns an array of module translations. */
  public static Translation2d[] getModuleTranslations() {
    return new Translation2d[] {
        new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY),
        new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY),
        new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY),
        new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY)
    };
  }
}
