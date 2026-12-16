package org.duewest.motors;

import org.wpilib.hardware.bus.CANPort;

public final class MotorFactory {

    private MotorFactory() {
    }

    /**
     * Creates a CTRE TalonFX motor.
     *
     * @param canId CAN ID of the motor
     * @return Appropriate motor implementation
     */
    public static BaseMotor createTalonFX(String name, String path, CANPort canPort, int canId, boolean motionMagicEnabled) {
        return new TalonFXMotor(name, path, canPort, canId, motionMagicEnabled);
    }

    /**
     * Creates a REV motor.
     *
     * @param canId CAN ID of the motor
     * @return Appropriate motor implementation
     */
    public static BaseMotor createSparkMax(String name, String path, CANPort canPort, int canId) {
        return new SparkMaxMotor(name, path, canPort, canId);
    }
}
