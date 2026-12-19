
package org.duewestrobotics.motors;

import org.duewestrobotics.motors.base_motor_utils.MotorLogger;
import org.duewestrobotics.motors.base_motor_utils.PIDFConfig;

public abstract class BaseMotor {

    MotorLogger logger;

    /**
     * Sets the motor output as a percentage of available voltage.
     *
     * @param output Output from -1.0 to 1.0
     */
    public abstract void set(double output);

    /**
     * Applies a voltage directly to the motor.
     *
     * @param voltage Voltage in volts
     */
    public abstract void setVoltage(double voltage);

    /**
     * Commands the motor to reach a target velocity.
     *
     * @param velocity Target velocity in rotations per second
     */
    public abstract void setVelocity(double velocity, int slot);

    /**
     * Commands the motor to reach a target position.
     *
     * @param position Target position in rotations
     */
    public abstract void setPosition(double position, int slot);

    /**
     * Makes this motor follow another motor.
     *
     * @param leader          Motor to follow
     * @param opposeDirection Whether to invert the follower output
     */
    public abstract void follow(BaseMotor leader, boolean opposeDirection);

    /**
     * Gets the current motor position.
     *
     * @return Position in rotations
     */
    public abstract double getPosition();

    /**
     * Gets the current motor velocity.
     *
     * @return Velocity in rotations per second
     */
    public abstract double getVelocity();

    /**
     * Gets the currently applied motor voltage.
     *
     * @return Voltage in volts
     */
    public abstract double getAppliedVoltage();

    /**
     * Gets the motor's current draw.
     *
     * @return Current in amps
     */
    public abstract double getCurrent();

    /**
     * Gets whether the motor is connected and functioning.
     *
     * @return True if connected
     */
    public abstract boolean isConnected();

    /**
     * Gets the motor's temperature.
     *
     * @return Temperature in degrees Celsius
     */
    public abstract double getTemperature();

    public abstract void setPIDF(int slot, PIDFConfig pidfConfig);

    public void periodicUpdateLogger() {
        if (logger != null)
            logger.periodicLog();
    }
}
