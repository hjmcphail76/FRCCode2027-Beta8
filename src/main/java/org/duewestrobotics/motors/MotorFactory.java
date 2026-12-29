package org.duewestrobotics.motors;

import org.duewestrobotics.motors.base_motor_utils.FFConfig;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.util.Nat;

public final class MotorFactory {

    private MotorFactory() {

    }

    /**
     * Creates a CTRE TalonFX motor.
     *
     * @param canId CAN ID of the motor
     * @return Appropriate motor implementation
     */
    public static BaseMotor createTalonFX(String name, String path, CANPort canPort, int canId,
            boolean motionMagicEnabled) {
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

    public static BaseMotor createTwoStateModeledSimMotor(String name, String path, LinearSystem<N2, N1, N2> model, DCMotor gearbox) {
        SimMotor motor = new SimMotor(name, path, model, gearbox);
        motor.setPIDF(0, new PIDFConfig(1,0,0, FFConfig.defaults()));
        return motor;
    }

    public static BaseMotor createOneStateModeledSimMotor(
            String name, String path, LinearSystem<N1, N1, N1> flywheel, DCMotor gearbox) {
        double a = flywheel.getA(0, 0);
        double b = flywheel.getB(0, 0);

        // x = [position, velocity]; position' = velocity, velocity' = a*velocity + b*u
        LinearSystem<N2, N1, N2> augmented = new LinearSystem<>(
                MatBuilder.fill(Nat.N2(), Nat.N2(), 0, 1, 0, a),
                MatBuilder.fill(Nat.N2(), Nat.N1(), 0, b),
                MatBuilder.fill(Nat.N2(), Nat.N2(), 1, 0, 0, 1),
                MatBuilder.fill(Nat.N2(), Nat.N1(), 0, 0));

        SimMotor motor = new SimMotor(name, path, augmented, gearbox);
        motor.setPIDF(0, new PIDFConfig(1,0,0, FFConfig.defaults()));
        return motor;
    }
}
