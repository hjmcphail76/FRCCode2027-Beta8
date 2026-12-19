package org.duewestrobotics.motors;

import java.util.function.Supplier;

import org.duewestrobotics.motors.base_motor_utils.FFConfig;
import org.duewestrobotics.motors.base_motor_utils.MotorLogger;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;
import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public class TalonFXMotor extends BaseMotor {
    private static final int CONFIG_RETRIES = 5;

    private final TalonFX talonFX;
    private final TalonFXConfiguration config;

    private boolean motionMagicEnabled;

    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0);
    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0);
    private final PositionVoltage positionRequest = new PositionVoltage(0);
    private final MotionMagicVelocityVoltage motionMagicVelocityRequest = new MotionMagicVelocityVoltage(0);
    private final MotionMagicVoltage motionMagicPositionRequest = new MotionMagicVoltage(0);

    public TalonFXMotor(String name, String path, CANPort canPort, int canId, boolean motionMagicEnabled) {
        this.talonFX = new TalonFX(canId, new CANBus(canPort));
        this.config = new TalonFXConfiguration();
        this.motionMagicEnabled = motionMagicEnabled;
        applyWithRetry("base configuration", () -> talonFX.getConfigurator().apply(config));

        logger = new MotorLogger(name, path, this);
    }

    /** Runs a CAN config call up to CONFIG_RETRIES times, since config calls can time out. */
    private void applyWithRetry(String what, Supplier<StatusCode> action) {
        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < CONFIG_RETRIES; i++) {
            status = action.get();
            if (status.isOK()) {
                return;
            }
        }
        System.err.println("TalonFX " + talonFX.getDeviceID() + " failed to apply " + what + ": " + status);
    }

    /** Switch between Motion Magic and plain PID control for setPosition/setVelocity. */
    public void setMotionMagicEnabled(boolean enabled) {
        this.motionMagicEnabled = enabled;
    }

    public boolean isMotionMagicEnabled() {
        return motionMagicEnabled;
    }


    public void setMotionMagicConfig(double cruiseVelocity, double acceleration, double jerk) {
        config.MotionMagic.MotionMagicCruiseVelocity = cruiseVelocity;
        config.MotionMagic.MotionMagicAcceleration = acceleration;
        config.MotionMagic.MotionMagicJerk = jerk;
        applyWithRetry("motion magic config", () -> talonFX.getConfigurator().apply(config.MotionMagic));
    }

    @Override
    public void set(double output) {
        dutyCycleRequest.Output = output;
        talonFX.setControl(dutyCycleRequest);
    }

    @Override
    public void setVoltage(double voltage) {
        voltageRequest.Output = voltage;
        talonFX.setControl(voltageRequest);
    }

    @Override
    public void setVelocity(double velocity, int slot) {
        if (motionMagicEnabled) {
            motionMagicVelocityRequest.Velocity = velocity;
            motionMagicVelocityRequest.Slot = slot;
            talonFX.setControl(motionMagicVelocityRequest);
        } else {
            velocityRequest.Velocity = velocity;
            velocityRequest.Slot = slot;
            talonFX.setControl(velocityRequest);
        }
    }

    @Override
    public void setPosition(double position, int slot) {
        if (motionMagicEnabled) {
            motionMagicPositionRequest.Position = position;
            motionMagicPositionRequest.Slot = slot;
            talonFX.setControl(motionMagicPositionRequest);
        } else {
            positionRequest.Position = position;
            positionRequest.Slot = slot;
            talonFX.setControl(positionRequest);
        }
    }

    @Override
    public void follow(BaseMotor leader, boolean opposeDirection) {
        if (!(leader instanceof TalonFXMotor talonLeader)) {
            throw new IllegalArgumentException(
                    "TalonFXMotor can only follow another TalonFXMotor (same CAN bus).");
        }
        talonFX.setControl(new Follower(
                talonLeader.talonFX.getDeviceID(),
                opposeDirection ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned));
    }

    @Override
    public double getPosition() {
        return talonFX.getPosition().getValueAsDouble();
    }

    @Override
    public double getVelocity() {
        return talonFX.getVelocity().getValueAsDouble();
    }

    @Override
    public double getAppliedVoltage() {
        return talonFX.getMotorVoltage().getValueAsDouble();
    }

    @Override
    public double getCurrent() {
        return talonFX.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public boolean isConnected() {
        return talonFX.isConnected();
    }

    @Override
    public double getTemperature() {
        return talonFX.getDeviceTemp().getValueAsDouble();
    }

    @Override
    public void setPIDF(int slot, PIDFConfig pidfConfig) {
        SlotConfigs slotConfigs = new SlotConfigs();
        slotConfigs.SlotNumber = slot;

        slotConfigs.kP = pidfConfig.P();
        slotConfigs.kI = pidfConfig.I();
        slotConfigs.kD = pidfConfig.D();

        FFConfig ffConfig = pidfConfig.ffConfig();

        slotConfigs.kS = ffConfig.kS();
        slotConfigs.kV = ffConfig.kV();
        slotConfigs.kA = ffConfig.kA();

        // kG is a single gain per slot: either an arm (scaled by cos(angle)) or a
        // constant elevator-style gravity term. Previously kG was overwritten by kCos.
        if (ffConfig.kCos() != 0) {
            slotConfigs.kG = ffConfig.kCos();
            slotConfigs.GravityType = GravityTypeValue.Arm_Cosine;
        } else {
            slotConfigs.kG = ffConfig.kG();
            slotConfigs.GravityType = GravityTypeValue.Elevator_Static;
        }

        applyWithRetry("PIDF slot " + slot, () -> talonFX.getConfigurator().apply(slotConfigs));

        if (ffConfig.kCosRatio() > 0) {
            config.Feedback.SensorToMechanismRatio = ffConfig.kCosRatio();
            applyWithRetry("feedback config", () -> talonFX.getConfigurator().apply(config.Feedback));
        }
    }
}