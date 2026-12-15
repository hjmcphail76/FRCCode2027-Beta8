package frc.robot.subsystems.intake;

import org.wpilib.hardware.bus.CANPort;

public class IntakeConstants {
    public enum IntakeState {
        HOME, INTAKE, OUTTAKE, DISABLED, IDLE, JOSTLE
    }

    public enum IntakeTransition {
        NONE,
        DEPLOYING,
        RETRACTING,
        HOMING
    }

    public static final CANPort INTAKE_SUBSYSTEM_CAN_PORT = CANPort.CAN_S1; // assumes the whole subsystem is on one CAN
                                                                            // loop
    public static final int INTAKE_ROLLER_MOTOR_CAN_ID = 5;
    public static final int INTAKE_DEPLOYMENT_MOTOR_CAN_ID = 5;
    public static final double INTAKE_SPEED = 1.0;
}