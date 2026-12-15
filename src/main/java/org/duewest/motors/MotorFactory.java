package org.duewest.motors;

import org.duewest.utils.CowboyUtils;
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
    public static BaseMotor createTalonFX(String name,CANPort canPort, int canId) {
        switch (CowboyUtils.getRobotState()) {
            case REAL:
                return new TalonFXMotor(canId);

            case SIM:
                return new SimMotor();

            case REPLAY:
                return new SimMotor();

            default:
                throw new IllegalStateException(
                    "Unsupported robot mode: " + CowboyUtils.getRobotState()
                );
        }
    }

    /**
     * Creates a REV motor.
     *
     * @param canId CAN ID of the motor
     * @return Appropriate motor implementation
     */
    public static BaseMotor createSparkMax(CANPort canPort, int canId) {
        switch (CowboyUtils.getRobotState()) {
            case REAL:
                return new SparkMaxMotor(canPort, canId);

            case SIM:
                return new SimMotor();

            case REPLAY:
                return new SimMotor();

            default:
                throw new IllegalStateException(
                    "Unsupported robot mode: " + CowboyUtils.getRobotState()
                );
        }
    }
}
