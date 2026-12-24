package frc.robot.subsystems.intake;

import org.duewestrobotics.motors.base_motor_utils.FFConfig;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;
import org.wpilib.hardware.bus.CANPort;

public class IntakeConstants {
    public enum IntakeState {
        HOME, INTAKE, OUTTAKE, DISABLED, IDLE, JOSTLE
    }

    public enum IntakeTransitionState {
        NONE,
        DEPLOYING,
        RETRACTING,
        HOMING
    }

    public static final CANPort INTAKE_SUBSYSTEM_CAN_PORT = CANPort.CAN_S1; // assumes the whole subsystem is on one CAN
                                                                            // loop
    public static final int ROLLER_MOTOR_CAN_ID = 14;
    public static final int DEPLOYMENT_MOTOR_CAN_ID = 15;
    public static final double INTAKE_ROLLER_SPEED = 1.0;

    public static final double INTAKE_DEPLOYED_POSITION = 3;
    public static final double INTAKE_RETRACTED_POSITION = 0;

    public static final double POSITION_TOLERANCE = .05;

    public static final PIDFConfig DEPLOYMENT_MOTOR_PIDF_CONFIG = new PIDFConfig(1, 0, 0, new FFConfig(0, 0, 0, 0, 0, 0));
}