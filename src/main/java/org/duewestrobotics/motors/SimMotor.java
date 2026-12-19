package org.duewestrobotics.motors;

import org.duewestrobotics.motors.base_motor_utils.MotorLogger;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Timer;

public class SimMotor extends BaseMotor {

    private enum Mode {
        VOLTAGE, VELOCITY, POSITION
    }

    private static final int NUM_SLOTS = 4;

    private final DCMotorSim motor;
    private final PIDController[] pidControllers = new PIDController[NUM_SLOTS];
    private final double[] kF = new double[NUM_SLOTS];

    private Mode mode = Mode.VOLTAGE;
    private int activeSlot = 0;
    private double setpoint = 0.0; // rotations (POSITION) or RPM (VELOCITY)
    private double appliedVolts = 0.0;

    private BaseMotor leader = null;
    private boolean opposeLeader = false;
    private double m_lastTimestamp = Timer.getTimestamp();

    public SimMotor(String name, String path, LinearSystem<N2, N1, N2> system, DCMotor gearbox) {
        motor = new DCMotorSim(
                system,
                gearbox,
                new double[0]);

        for (int i = 0; i < NUM_SLOTS; i++) {
            pidControllers[i] = new PIDController(0, 0, 0);
        }

        logger = new MotorLogger(name, path, this);
    }

    @Override
    public void periodicUpdateLogger() {
        if (logger != null)
            logger.periodicLog();
        double currentTimestamp = Timer.getTimestamp();
        double dt = currentTimestamp - m_lastTimestamp;
        m_lastTimestamp = currentTimestamp;

        simMotorUpdate(dt);
    }

    private void simMotorUpdate(double dtSeconds) {
        if (leader != null) {
            double v = leader.getAppliedVoltage();
            appliedVolts = opposeLeader ? -v : v;
        } else {
            switch (mode) {
                case VELOCITY -> appliedVolts = pidControllers[activeSlot].calculate(getVelocity(), setpoint)
                        + kF[activeSlot] * setpoint;
                case POSITION -> appliedVolts = pidControllers[activeSlot].calculate(getPosition(), setpoint);
                case VOLTAGE -> {
                    /* appliedVolts already set */ }
            }
        }
        appliedVolts = Math.clamp(appliedVolts, -12.0, 12.0);
        motor.setInputVoltage(appliedVolts);
        motor.update(dtSeconds);
    }

    @Override
    public void set(double output) {
        mode = Mode.VOLTAGE;
        appliedVolts = Math.clamp(output, -1.0, 1.0) * 12.0;
    }

    @Override
    public void setVoltage(double voltage) {
        mode = Mode.VOLTAGE;
        appliedVolts = voltage;
    }

    /** @param velocity target in RPM */
    @Override
    public void setVelocity(double velocity, int slot) {
        mode = Mode.VELOCITY;
        activeSlot = slot;
        setpoint = velocity;
    }

    /** @param position target in rotations */
    @Override
    public void setPosition(double position, int slot) {
        mode = Mode.POSITION;
        activeSlot = slot;
        setpoint = position;
    }

    @Override
    public void follow(BaseMotor leader, boolean opposeDirection) {
        this.leader = leader;
        this.opposeLeader = opposeDirection;
    }

    @Override
    public double getPosition() {
        return Units.radiansToRotations(motor.getAngularPosition());
    }

    @Override
    public double getVelocity() {
        return Units.radiansPerSecondToRotationsPerMinute(motor.getAngularVelocity());
    }

    @Override
    public double getAppliedVoltage() {
        return appliedVolts;
    }

    @Override
    public double getCurrent() {
        return Math.abs(motor.getCurrentDraw());
    }

    @Override
    public boolean isConnected() {
        return true;
    }

    @Override
    public double getTemperature() {
        return 25.0; // not modeled
    }

    @Override
    public void setPIDF(int slot, PIDFConfig pidfConfig) {
        pidControllers[slot].setPID(pidfConfig.P(), pidfConfig.I(), pidfConfig.D());
        // kF[slot] = pidfConfig.ffConfig();
    }
}