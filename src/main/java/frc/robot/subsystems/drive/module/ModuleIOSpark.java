// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.


package frc.robot.subsystems.drive.module;


import static frc.robot.subsystems.drive.constants.DriveConstants.*;


import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.math.util.MathUtil;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import frc.robot.subsystems.drive.SparkOdometryThread;
import frc.robot.subsystems.drive.constants.AlphaConstants;
import frc.robot.subsystems.drive.constants.AlphaConstants.SparkModuleConfig;
import frc.robot.utils.SparkUtil;
import java.util.Queue;
import java.util.function.DoubleSupplier;


/**
 * Module IO implementation for Spark Flex drive motor controller, Spark Max turn motor controller,
 * and duty cycle absolute encoder.
 */
public class ModuleIOSpark implements ModuleIO {
  // Hardware objects
  private final SparkBase driveSpark;
  private final SparkBase turnSpark;
  private final RelativeEncoder driveEncoder;
  private final RelativeEncoder turnRelativeEncoder;


  // Closed loop controllers
  private final SparkClosedLoopController driveController;
  private final SparkClosedLoopController turnController;


  // Queue inputs from odometry thread
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;


  // Connection debouncers
  private final Debouncer driveConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);
  private final Debouncer turnConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);


  public ModuleIOSpark(SparkModuleConfig moduleConfig, CANPort canPort) {
    driveSpark = new SparkFlex(canPort, moduleConfig.driveCanId(), MotorType.kBrushless);
    turnSpark = new SparkMax(canPort, moduleConfig.turnCanId(), MotorType.kBrushless);
    driveEncoder = driveSpark.getEncoder();
    turnRelativeEncoder = turnSpark.getEncoder();
    driveController = driveSpark.getClosedLoopController();
    turnController = turnSpark.getClosedLoopController();


    var driveConfig = new SparkFlexConfig();
    driveConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(AlphaConstants.DRIVE_CURRENT_LIMIT)
        .voltageCompensation(12.0);
    driveConfig
        .encoder
        .quadratureMeasurementPeriod(10)
        .quadratureAverageDepth(2);
    driveConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(AlphaConstants.DRIVE_KP, 0.0, AlphaConstants.DRIVE_KD);
    driveConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / AlphaConstants.ODOMETRY_FREQUENCY_HZ))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    SparkUtil.tryUntilOk(
        driveSpark,
        5,
        () ->
            driveSpark.configure(
                driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    SparkUtil.tryUntilOk(driveSpark, 5, () -> driveEncoder.setPosition(0.0));


    // Configure turn motor
    var turnConfig = new SparkMaxConfig();
    turnConfig
        .inverted(moduleConfig.turnInverted())
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(AlphaConstants.TURN_CURRENT_LIMIT)
        .voltageCompensation(12.0);
    turnConfig
        .absoluteEncoder
        .inverted(moduleConfig.turnEncoderInverted())
        .averageDepth(2);
    turnConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(
            AlphaConstants.TURN_PID_MIN_INPUT, AlphaConstants.TURN_PID_MAX_INPUT)
        .pid(AlphaConstants.TURN_KP, 0.0, AlphaConstants.TURN_KD);
    turnConfig
        .signals
        .absoluteEncoderPositionAlwaysOn(true)
        .absoluteEncoderPositionPeriodMs((int) (1000.0 / AlphaConstants.ODOMETRY_FREQUENCY_HZ))
        .absoluteEncoderVelocityAlwaysOn(true)
        .absoluteEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    SparkUtil.tryUntilOk(
        turnSpark,
        5,
        () ->
            turnSpark.configure(
                turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));


    // Create odometry queues
    timestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        SparkOdometryThread.getInstance().registerSignal(driveSpark, this::getDriveRelativeEncoderPositionWithConversion);
    turnPositionQueue =
        SparkOdometryThread.getInstance().registerSignal(turnSpark, this::getTurnRelativeEncoderPositionWithConversion);
  }

    /**
   * Since REV API deprecated the .positionConversionFactor and .velocityConversionFactor setter methods,
   * we handle that here ourselves.
   * @return module wheel rotations in radians
   */
  public double getDriveRelativeEncoderPositionWithConversion(){
    return driveEncoder.getPosition().get(Double.valueOf(0)) * AlphaConstants.DRIVE_ENCODER_POSITION_FACTOR;
  }

  /**
   * Since REV API deprecated the .positionConversionFactor and .velocityConversionFactor setter methods,
   * we handle that here ourselves.
   * @return module wheel velocity in radians/sec
   */
  public double getDriveRelativeEncoderVelocityWithConversion(){
    return driveEncoder.getVelocity().get(Double.valueOf(0)) * AlphaConstants.DRIVE_ENCODER_VELOCITY_FACTOR;
  }

  /**
   * Since REV API deprecated the .positionConversionFactor and .velocityConversionFactor setter methods,
   * we handle that here ourselves.
   * @return module wheel rotations in radians
   */
  public double getTurnRelativeEncoderPositionWithConversion(){
    return turnRelativeEncoder.getPosition().get(Double.valueOf(0)) * AlphaConstants.DRIVE_ENCODER_POSITION_FACTOR;
  }

  /**
   * Since REV API deprecated the .positionConversionFactor and .velocityConversionFactor setter methods,
   * we handle that here ourselves.
   * @return module wheel velocity in radians/sec
   */
  public double getTurnRelativeEncoderVelocityWithConversion(){
    return turnRelativeEncoder.getVelocity().get(Double.valueOf(0)) * AlphaConstants.DRIVE_ENCODER_VELOCITY_FACTOR;
  }



  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // Update drive inputs
    SparkUtil.sparkStickyFault = false;
    SparkUtil.ifOk(
        driveSpark, this::getDriveRelativeEncoderPositionWithConversion, (value) -> inputs.drivePositionRad = value);
    SparkUtil.ifOk(
        driveSpark, this::getDriveRelativeEncoderVelocityWithConversion, (value) -> inputs.driveVelocityRadPerSec = value);
    SparkUtil.ifOk(
        driveSpark,
        new DoubleSupplier[] { ()->driveSpark.getAppliedOutput().get(Double.valueOf(0)), ()->driveSpark.getBusVoltage().get(Double.valueOf(0))},
        (values) -> inputs.driveAppliedVolts = values[0] * values[1]);
    SparkUtil.ifOk(
        driveSpark, driveSpark::getOutputCurrent, (value) -> inputs.driveCurrentAmps = value); //TODO: Finish implementing these lamdas like this:  ()->driveSpark.getBusVoltage().get(Double.valueOf(0))
    inputs.driveConnected = driveConnectedDebounce.calculate(!SparkUtil.sparkStickyFault);


    // Update turn inputs
    SparkUtil.sparkStickyFault = false;
    SparkUtil.ifOk(
        turnSpark,
        turnRelativeEncoder::getPosition,
        (value) -> inputs.turnPosition = new Rotation2d(value));
    SparkUtil.ifOk(
        turnSpark, turnRelativeEncoder::getVelocity, (value) -> inputs.turnVelocityRadPerSec = value);
    SparkUtil.ifOk(
        turnSpark,
        new DoubleSupplier[] {turnSpark::getAppliedOutput, turnSpark::getBusVoltage},
        (values) -> inputs.turnAppliedVolts = values[0] * values[1]);
    SparkUtil.ifOk(
        turnSpark, turnSpark::getOutputCurrent, (value) -> inputs.turnCurrentAmps = value);
    inputs.turnConnected = turnConnectedDebounce.calculate(!SparkUtil.sparkStickyFault);


    // Update odometry inputs
    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad =
        drivePositionQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryTurnPositions =
        turnPositionQueue.stream()
            .map((Double value) -> new Rotation2d(value))
            .toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }


  @Override
  public void setDriveOpenLoop(double output) {
    driveSpark.setVoltage(output);
  }


  @Override
  public void setTurnOpenLoop(double output) {
    turnSpark.setVoltage(output);
  }


  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    double ffVolts =
        AlphaConstants.DRIVE_KS * Math.signum(velocityRadPerSec)
            + AlphaConstants.DRIVE_KV * velocityRadPerSec;
    driveController.setSetpoint(
        velocityRadPerSec,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }


  @Override
  public void setTurnPosition(Rotation2d rotation) {
    double setpoint =
        MathUtil.inputModulus(
            rotation.getRadians(),
            AlphaConstants.TURN_PID_MIN_INPUT,
            AlphaConstants.TURN_PID_MAX_INPUT);
    turnController.setSetpoint(setpoint, ControlType.kPosition);
  }
}



