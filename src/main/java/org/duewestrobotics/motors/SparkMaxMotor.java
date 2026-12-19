package org.duewestrobotics.motors;

import org.duewestrobotics.motors.base_motor_utils.FFConfig;
import org.duewestrobotics.motors.base_motor_utils.MotorLogger;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;
import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class SparkMaxMotor extends BaseMotor {

    private final SparkMax sparkMax;
    private final SparkMaxConfig config;

    public SparkMaxMotor(String name, String path, CANPort canPort, int canId) {
        this.sparkMax = new SparkMax(canPort, canId, MotorType.kBrushless);
        this.config = new SparkMaxConfig();

        logger = new MotorLogger(name, path, this);
    }

    private static ClosedLoopSlot toSlot(int slot) {
        ClosedLoopSlot[] slots = ClosedLoopSlot.values();
        if (slot < 0 || slot >= slots.length) {
            return slots[0];
        }
        return slots[slot];
    }

    private void applyConfig() {
        sparkMax.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void set(double output) {
        sparkMax.setThrottle(output);
    }

    @Override
    public void setVoltage(double voltage) {
        sparkMax.setVoltage(voltage);
    }

    @Override
    /**
     * @param velocity Velocity of the motor in RPM
     * @param slot REV slots 0-3
     */
    public void setVelocity(double velocity, int slot) {
        sparkMax.getClosedLoopController().setSetpoint(velocity, ControlType.kVelocity, toSlot(slot));
    }

    @Override
    public void setPosition(double position, int slot) {
        sparkMax.getClosedLoopController().setSetpoint(position, ControlType.kPosition, toSlot(slot));
    }

    @Override
    public void follow(BaseMotor leader, boolean opposeDirection) {
        if (leader instanceof SparkMaxMotor sparkLeader) {
            config.follow(sparkLeader.sparkMax.getDeviceId(), opposeDirection);
            applyConfig();
        } else {
            throw new IllegalArgumentException(
                    "Spark MAX cannot follow a different motor controller type.");
        }
    }

    @Override
    public double getPosition() {
        return sparkMax.getEncoder().getPosition().get(-1.0);
    }

    @Override
    public double getVelocity() {
        return sparkMax.getEncoder().getVelocity().get(-1.0);

    }

    @Override
    public double getAppliedVoltage() {
        return sparkMax.getAppliedOutput().get(0.0) * sparkMax.getBusVoltage().get(0.0);
    }

    @Override
    public double getCurrent() {
        return sparkMax.getOutputCurrent().get(0.0);
    }

    @Override
    public boolean isConnected() {
        return getPosition() != 0.0 || getVelocity() != 0.0 || getAppliedVoltage() != 0.0;
    }

    @Override
    public double getTemperature() {
        return sparkMax.getMotorTemperature().get(0.0);
    }

    @Override
    public void setPIDF(int slot, PIDFConfig pidfConfig) {
        ClosedLoopSlot closedLoopSlot = toSlot(slot);
        FFConfig ffConfig = pidfConfig.ffConfig();

        config.closedLoop.pid(pidfConfig.P(), pidfConfig.I(), pidfConfig.D(), closedLoopSlot);

        config.closedLoop.feedForward
                .kS(ffConfig.kS(), closedLoopSlot)
                .kV(ffConfig.kV(), closedLoopSlot)
                .kA(ffConfig.kA(), closedLoopSlot);

        if (ffConfig.kCos() != 0) {
            config.closedLoop.feedForward
                    .kG(0, closedLoopSlot)
                    .kCos(ffConfig.kCos(), closedLoopSlot)
                    .kCosRatio(ffConfig.kCosRatio(), closedLoopSlot);
        } else {
            config.closedLoop.feedForward
                    .kG(ffConfig.kG(), closedLoopSlot)
                    .kCos(0, closedLoopSlot);
        }

        applyConfig();
    }
}