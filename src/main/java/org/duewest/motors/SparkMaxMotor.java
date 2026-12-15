package org.duewest.motors;

import org.wpilib.hardware.bus.CANPort;

import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class SparkMaxMotor implements BaseMotor {

    private final SparkMax sparkMax;
    private final SparkMaxConfig config;

    public SparkMaxMotor(CANPort canPort, int canId) {
        sparkMax = new SparkMax(canPort, canId, MotorType.kBrushless);
        config = new SparkMaxConfig();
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
    public void setVelocity(double velocity) {
        sparkMax.getClosedLoopController().setSetpoint(velocity, ControlType.kVelocity);
    }

    @Override
    public void setPosition(double position) {
        sparkMax.getClosedLoopController().setSetpoint(position, ControlType.kPosition);
    }

    @Override
    public void follow(BaseMotor leader, boolean opposeDirection) {
        if (leader instanceof SparkMaxMotor sparkLeader) {
            config.follow(sparkLeader.sparkMax.getDeviceId(), opposeDirection);
        } else {
            throw new IllegalArgumentException(
                    "Spark MAX cannot follow a different motor controller type.");
        }
    }

    @Override
    public void stop() {
        sparkMax.stopMotor();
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
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getAppliedVoltage'");
    }

    @Override
    public double getCurrent() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getCurrent'");
    }

    @Override
    public boolean isConnected() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'isConnected'");
    }

    @Override
    public double getTemperature() {
        // TODO Auto-generated method stub
        throw new UnsupportedOperationException("Unimplemented method 'getTemperature'");
    }
}
