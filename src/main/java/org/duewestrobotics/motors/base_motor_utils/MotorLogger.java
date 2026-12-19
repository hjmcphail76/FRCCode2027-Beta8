package org.duewestrobotics.motors.base_motor_utils;

import org.duewestrobotics.motors.BaseMotor;
import org.duewestrobotics.motors.SimMotor;
import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.TalonFX;

public class MotorLogger {
    private String name;
    private String path;
    private BaseMotor motor;

    public MotorLogger(String name, String path, BaseMotor motor) {
        this.name = name;
        this.path = path;
        this.motor = motor;
    }

    public void periodicLog() {
        Logger.recordOutput(path + "/" + name + "/isConnected", motor.isConnected());
        Logger.recordOutput(path + "/" + name + "/temperature", motor.getTemperature());
        Logger.recordOutput(path + "/" + name + "/position", motor.getPosition());
        Logger.recordOutput(path + "/" + name + "/velocity", motor.getVelocity());
    }

}
