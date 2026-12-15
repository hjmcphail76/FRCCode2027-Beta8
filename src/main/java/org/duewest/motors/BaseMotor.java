
package org.duewest.motors;

public interface BaseMotor {

    /**
     * Sets the motor output as a percentage of available voltage.
     *
     * @param output Output from -1.0 to 1.0
     */
    void set(double output);

    /**
     * Applies a voltage directly to the motor.
     *
     * @param voltage Voltage in volts
     */
    void setVoltage(double voltage);

    /**
     * Commands the motor to reach a target velocity.
     *
     * @param velocity Target velocity in rotations per second
     */
    void setVelocity(double velocity);

    /**
     * Commands the motor to reach a target position.
     *
     * @param position Target position in rotations
     */
    void setPosition(double position);

    /**
     * Makes this motor follow another motor.
     *
     * @param leader Motor to follow
     * @param opposeDirection Whether to invert the follower output
     */
    void follow(BaseMotor leader, boolean opposeDirection);

    /**
     * Stops motor output.
     */
    void stop();

    /**
     * Gets the current motor position.
     *
     * @return Position in rotations
     */
    double getPosition();

    /**
     * Gets the current motor velocity.
     *
     * @return Velocity in rotations per second
     */
    double getVelocity();

    /**
     * Gets the currently applied motor voltage.
     *
     * @return Voltage in volts
     */
    double getAppliedVoltage();

    /**
     * Gets the motor's current draw.
     *
     * @return Current in amps
     */
    double getCurrent();

    /**
     * Gets whether the motor is connected and functioning.
     *
     * @return True if connected
     */
    boolean isConnected();

    /**
     * Gets the motor's temperature.
     *
     * @return Temperature in degrees Celsius
     */
    double getTemperature();
}
