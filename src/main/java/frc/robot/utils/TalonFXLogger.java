package frc.robot.utils;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.hardware.TalonFX;

public class TalonFXLogger {
    private String name;
    private String path;
    private TalonFX motor;

    public TalonFXLogger(String name, String path, TalonFX motor) {
        this.name = name;
        this.path = path;
        this.motor = motor;
    }

    public void periodicLog() {
        Logger.recordOutput(path + "/" + name + "/isConnected", motor.isConnected());
        Logger.recordOutput(path + "/" + name + "/temperature", motor.getDeviceTemp().getValueAsDouble());
        Logger.recordOutput(path + "/" + name + "/position", motor.getPosition().getValueAsDouble());
        Logger.recordOutput(path + "/" + name + "/velocity", motor.getVelocity().getValueAsDouble());
        Logger.recordOutput(path + "/" + name + "/controlMode", motor.getControlMode().getValue().toString());

        

    }

}
