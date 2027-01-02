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
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;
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
import frc.robot.subsystems.CowboyCoordinator;
import frc.robot.subsystems.drive.constants.DriveConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.PIDAutoAlignConstants;
import frc.robot.subsystems.drive.constants.DriveConstants.TeleopInputConstants;
import frc.robot.subsystems.drive.constants.TunerConstants;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOInputsAutoLogged;
import frc.robot.subsystems.drive.module.Module;
import frc.robot.subsystems.drive.module.ModuleIO;
import frc.robot.subsystems.drive.sheriff_scanner.LidarIO;
import frc.robot.subsystems.drive.sheriff_scanner.LidarRealIO;
import frc.robot.subsystems.drive.sheriff_scanner.LidarSimIO;

import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.DoubleSupplier;

import org.duewestrobotics.utils.TimestampedPose;
import org.duewestrobotics.utils.TunablePIDController;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class Drive extends SubsystemBase {
  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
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

  LidarIO lidarIO = RobotConstants.currentMode == Mode.SIM
      ? new LidarSimIO(this::samplePoseAtTime, this::getChassisVelocitiesRobotRelative)
      : new LidarRealIO(this::samplePoseAtTime, this::getChassisVelocitiesRobotRelative);

  private final FollowPathV2.Builder bLinePathBuilder;

  public enum DriveState {
    DISABLED,
    TELEOP_REGULAR,
    TELEOP_ROTATION_OVERRIDE,
    PID_AUTO_ALIGN,
    PID_AUTO_ALIGN_OBSTACLE_AVOIDANCE,
    EXTERNAL_COMMAND // entered automatically while a command requires Drive. Do not request it.
  }

  private DriveState currentState = DriveState.DISABLED;
  private DriveState wantedState = DriveState.DISABLED;

  private final TunablePIDController alignXController = new TunablePIDController("Drive/PID/X",
      PIDAutoAlignConstants.XY_P, PIDAutoAlignConstants.XY_I, PIDAutoAlignConstants.XY_D);
  private final TunablePIDController alignYController = new TunablePIDController("Drive/PID/Y",
      PIDAutoAlignConstants.XY_P, PIDAutoAlignConstants.XY_I, PIDAutoAlignConstants.XY_D);
  private final TunablePIDController alignRotController = new TunablePIDController("Drive/PID/ROT",
      PIDAutoAlignConstants.ROT_P, PIDAutoAlignConstants.ROT_I, PIDAutoAlignConstants.ROT_D);

  private Pose2d pidAutoAlignTarget = null; // if set to null, it will break out of autoalign and go back to the
                                            // previous state

  private DoubleSupplier teleopX = () -> 0.0, teleopY = () -> 0.0, teleopRot = () -> 0.0;

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;

    alignRotController.enableContinuousInput(-Math.PI, Math.PI);
    alignXController.setTolerance(PIDAutoAlignConstants.ALIGN_POSITION_TOLERANCE);
    alignYController.setTolerance(PIDAutoAlignConstants.ALIGN_POSITION_TOLERANCE);
    alignRotController.setTolerance(PIDAutoAlignConstants.ALIGN_ANGLE_TOLERANCE);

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

  public void setTeleopDriveJoystickAxisSuppliers(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot) {
    teleopX = x;
    teleopY = y;
    teleopRot = rot;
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
      Logger.recordOutput("Drive/Setpoints", new SwerveModuleVelocity[] {});

      Logger.recordOutput("Drive/SetpointsOptimized", new SwerveModuleVelocity[] {});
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

        if (gyroInputs.odometryYawPositions.length > 0) {
          rawGyroRotation = gyroInputs.odometryYawPositions[i];
        }
        else {
          rawGyroRotation = gyroInputs.yawPosition;
        }

      } else {
        // Use the angle delta from the kinematics and module deltas
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      // Apply update
      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }

    updateOdometrySensorMeasurements();
    lidarIO.updateObstacles();
    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && RobotConstants.currentMode != Mode.SIM);

    // Drive state machine

    if (RobotState.isDisabled()) {
      wantedState = DriveState.DISABLED;
    }

    DriveState previousState = currentState;
    currentState = handleStateTransitions();

    if (currentState == DriveState.PID_AUTO_ALIGN && previousState != DriveState.PID_AUTO_ALIGN) {
      resetPIDAutoAlignControllers();
    }

    Logger.recordOutput("Drive/CurrentState", currentState);
    Logger.recordOutput("Drive/WantedState", wantedState);

    applyStates();
  }

  private DriveState handleStateTransitions() {
    // drive has no lower dependencies to wait on, so there are no
    // transition states. These checks just decide whether a wanted state is
    // allowed.
    if (wantedState == DriveState.DISABLED) {
      return DriveState.DISABLED;
    }

    if (getCurrentCommand() != null) {
      return DriveState.EXTERNAL_COMMAND;
    }

    switch (wantedState) {
      case DriveState.DISABLED -> {
        return DriveState.DISABLED;
      }
      case DriveState.PID_AUTO_ALIGN -> {
        return pidAutoAlignTarget != null ? DriveState.PID_AUTO_ALIGN : DriveState.TELEOP_REGULAR;
      }
      case DriveState.PID_AUTO_ALIGN_OBSTACLE_AVOIDANCE -> {
        return pidAutoAlignTarget != null ? DriveState.PID_AUTO_ALIGN_OBSTACLE_AVOIDANCE : DriveState.TELEOP_REGULAR;
      }
      case DriveState.EXTERNAL_COMMAND -> {
        // Not requestable, internally detects a command being executed. If this is
        // tried, we put drive into teleop
        return DriveState.TELEOP_REGULAR;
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
        runChassisVelocities(DriveConstants.ZERO_CHASSIS_VELOCITIES, false, false);
      }

      case PID_AUTO_ALIGN -> {
        runChassisVelocities(computeFieldRelativePIDAutoAlign(), true, false);
      }
      case TELEOP_REGULAR -> {
        Translation2d linearVelocity = getLinearVelocityFromJoysticks(teleopX.getAsDouble(),
            teleopY.getAsDouble());

        double omega = MathUtil.applyDeadband(teleopRot.getAsDouble(),
            TeleopInputConstants.DEADBAND);

        omega = Math.copySign(omega * omega, omega);

        ChassisVelocities speeds = new ChassisVelocities(
            linearVelocity.getX()
                * getMaxLinearSpeedMetersPerSec()
                * TeleopInputConstants.MAX_DRIVE_PERCENTAGE,
            linearVelocity.getY()
                * getMaxLinearSpeedMetersPerSec()
                * TeleopInputConstants.MAX_DRIVE_PERCENTAGE,
            omega
                * getMaxAngularSpeedRadPerSec()
                * TeleopInputConstants.MAX_DRIVE_PERCENTAGE);

        runChassisVelocities(speeds, true, true);
      }

      case PID_AUTO_ALIGN_OBSTACLE_AVOIDANCE -> {// lidar stuff
        ChassisVelocities ogSpeeds = computeFieldRelativePIDAutoAlign();
        ChassisVelocities newSpeeds = lidarIO.filter(getChassisVelocitiesRobotRelative(), getPose());

        Logger.recordOutput("Avoidance/NewSpeeds", newSpeeds);
        Logger.recordOutput("Avoidance/OriginalSpeeds", ogSpeeds);

        runChassisVelocities(newSpeeds, true, false);
      }

      case TELEOP_ROTATION_OVERRIDE -> {
      }
      case EXTERNAL_COMMAND -> {
        // A command owns the modules (B-Line, SysId...)
      }

    }
  }

  private ChassisVelocities computeFieldRelativePIDAutoAlign() {
    Pose2d current = getPose();
    Pose2d target = pidAutoAlignTarget; // non-null, guaranteed by handleStateTransitions()

    ChassisVelocities fieldSpeeds = new ChassisVelocities(
        Math.clamp(alignXController.calculate(current.getX(), target.getX()),
            -PIDAutoAlignConstants.ALIGN_MAX_LINEAR_SPEED, PIDAutoAlignConstants.ALIGN_MAX_LINEAR_SPEED),
        Math.clamp(alignYController.calculate(current.getY(), target.getY()),
            -PIDAutoAlignConstants.ALIGN_MAX_LINEAR_SPEED, PIDAutoAlignConstants.ALIGN_MAX_LINEAR_SPEED),
        Math.clamp(alignRotController.calculate(
            current.getRotation().getRadians(), target.getRotation().getRadians()),
            -PIDAutoAlignConstants.ALIGN_MAX_ANGULAR_SPEED, PIDAutoAlignConstants.ALIGN_MAX_ANGULAR_SPEED));

    Logger.recordOutput("Drive/AutoAlign/Target", target);
    Logger.recordOutput("Drive/AutoAlign/AtTarget", atPIDAutoAlignTarget());
    return fieldSpeeds;
  }

  public void setPIDAutoAlignTarget(Pose2d pose) {
    pidAutoAlignTarget = pose;
  }

  public Pose2d getPIDAutoAlignTarget() {
    return pidAutoAlignTarget;
  }

  public boolean atPIDAutoAlignTarget() {
    return currentState == DriveState.PID_AUTO_ALIGN
        && alignXController.atSetpoint()
        && alignYController.atSetpoint()
        && alignRotController.atSetpoint();
  }

  private void resetPIDAutoAlignControllers() {
    alignXController.reset();
    alignYController.reset();
    alignRotController.reset();
  }

  public FollowPathV2.Builder getBLineBuilder() {
    return bLinePathBuilder;
  }

  private void updateOdometrySensorMeasurements() {

    // PV poses:

    TimestampedPose timestampedPose;
    while ((timestampedPose = CowboyCoordinator.getAprilTagCameraMeasurments().poll()) != null) {
      poseEstimator.addVisionMeasurement(timestampedPose.pose(), timestampedPose.timestamp());
    }
  }

  /**
   * @param speeds Speeds in meters/sec
   */
  public void runChassisVelocities(ChassisVelocities speeds, boolean fieldRelative, boolean shouldFlipRotation) {
    // Calculate module setpoints
    ChassisVelocities discreteSpeeds = speeds.discretize(0.02);

    boolean isFlipped = MatchState.getAlliance().isPresent()
        && MatchState.getAlliance().get() == Alliance.RED;

    // if feeding in field reliative, convert to local robot reliative.

    discreteSpeeds = fieldRelative
        ? discreteSpeeds.toRobotRelative(
            isFlipped ? (shouldFlipRotation ? getRotation().plus(Rotation2d.PI) : getRotation()) : getRotation())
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

  private void runChassisVelocitiesBline(ChassisVelocities speeds) {
    ChassisVelocities out = speeds;
    runChassisVelocities(out, false, true);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Stops the drive. */
  public void stop() {
    runChassisVelocities(new ChassisVelocities(), false, false);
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
  @AutoLogOutput(key = "Drive/Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Pose2d samplePoseAtTime(double timeStamp) {
    return poseEstimator.sampleAt(timeStamp).orElse(getPose());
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

  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    // Apply deadband
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), TeleopInputConstants.DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

    // Square magnitude for more precise control
    linearMagnitude = linearMagnitude * linearMagnitude;

    // Return new linear velocity
    return new Pose2d(Translation2d.ZERO, linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.ZERO))
        .getTranslation();
  }
}
