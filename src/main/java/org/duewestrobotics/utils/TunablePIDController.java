package org.duewestrobotics.utils;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.math.controller.PIDController;

/**
 * PIDController with gains that can be modified at runtime via the dashboard
 * (tuning mode).
 *
 * <p>
 * Extends WPILib PIDController to allow hot-swapping of PID gains without
 * recompiling.
 * </p>
 */

public class TunablePIDController extends PIDController {
    private final LoggedNetworkNumber tunableKP;
    private final LoggedNetworkNumber tunableKI;
    private final LoggedNetworkNumber tunableKD;

    /**
     * Construct a TunablePIDController with initial gains.
     *
     * @param name the name prefix used for dashboard entries
     * @param kp   initial proportional gain
     * @param ki   initial integral gain
     * @param kd   initial derivative gain
     */
    public TunablePIDController(String pathName, double kp, double ki, double kd) {
        super(kp, ki, kd);

        tunableKP = new LoggedNetworkNumber(pathName + "/KP", kp);
        tunableKI = new LoggedNetworkNumber(pathName + "/KI", ki);
        tunableKD = new LoggedNetworkNumber(pathName + "/KD", kd);
    }

    /**
     * Update gains from the dashboard if they have changed.
     *
     * <p>
     * Should be called periodically (typically once per robot loop).
     * </p>
     */
    public void update() {

        this.setP(tunableKP.get());

        this.setI(tunableKI.get());

        this.setD(tunableKD.get());

    }
}