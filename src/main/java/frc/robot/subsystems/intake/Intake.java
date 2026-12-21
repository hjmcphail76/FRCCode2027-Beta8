package frc.robot.subsystems.intake;

import org.duewestrobotics.motors.BaseMotor;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;

import frc.robot.subsystems.intake.IntakeConstants.IntakeState;
import frc.robot.subsystems.intake.IntakeConstants.IntakeTransitionState;

/**
 * Example state machine subsystem.
 *
 * Rules:
 * - wantedState is set from outside (Superstructure) via setWantedState().
 * - currentState and transitioningState are ONLY changed in handleTransitions().
 * - A transition is committed: once started, only handleTransitions() ends it.
 * - DISABLED always aborts any transition and zeroes the motors.
 * - Other code asks atState() to know if the subsystem is ready.
 */
public class Intake extends SubsystemBase {

    private static final double POSITION_TOLERANCE = 2.5;

    private final BaseMotor pivotMotor;
    private final BaseMotor rollerMotor;

    private IntakeState currentState = IntakeState.DISABLED;
    private IntakeState wantedState = IntakeState.DISABLED;
    private IntakeTransitionState transitioningState = IntakeTransitionState.NONE;

    // Last/current commanded pivot position, used to hold the mechanism at a point... if we disable, it gets set to null so we use wrapper class
    private Double pivotTarget = null;

    public Intake(BaseMotor pivotMotor, BaseMotor rollerMotor) {
        this.pivotMotor = pivotMotor;
        this.rollerMotor = rollerMotor;
    }

    public void setWantedState(IntakeState state) {
        wantedState = state;
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    /** True only when we are in the state AND no transition is in progress. */
    public boolean atState(IntakeState state) {
        return currentState == state
                && transitioningState == IntakeTransitionState.NONE;
    }

    /** States that need the intake deployed */
    private boolean needsDeployed(IntakeState state) {
        return state == IntakeState.INTAKE
                || state == IntakeState.OUTTAKE
                || state == IntakeState.JOSTLE;
    }

    //helper methods to check system positions

    private boolean isDeployed() {
        return Math.abs(pivotMotor.getPosition() - IntakeConstants.INTAKE_DEPLOYED_POSITION) < POSITION_TOLERANCE;
    }

    private boolean isRetracted() {
        return Math.abs(pivotMotor.getPosition() - IntakeConstants.INTAKE_RETRACTED_POSITION) < POSITION_TOLERANCE;
    }

    /**
     * Decides what currentState is. Starts, runs and finishes transitions. When no
     * transition is active, currentState simply follows wantedState.
     */
    private void handleTransitions() {

        if (wantedState == IntakeState.DISABLED) {
            transitioningState = IntakeTransitionState.NONE;
            currentState = IntakeState.DISABLED;
            return;
        }

        // Start a transition only if the wanted state needs something we don't have
        // yet. Intake and outtake need the intake dropped first.
        if (transitioningState == IntakeTransitionState.NONE
                && needsDeployed(wantedState) && !isDeployed()) {
            transitioningState = IntakeTransitionState.DEPLOYING;
        }

        switch (transitioningState) {

            case DEPLOYING -> {
                pivotTarget = IntakeConstants.INTAKE_DEPLOYED_POSITION;
                pivotMotor.setPosition(pivotTarget, 0);

                if (isDeployed()) {
                    currentState = wantedState;
                    transitioningState = IntakeTransitionState.NONE;
                }
            }

            // Not started automatically. Kept for when something asks for a retract.
            case RETRACTING -> {
                pivotTarget = IntakeConstants.INTAKE_RETRACTED_POSITION;
                pivotMotor.setPosition(pivotTarget, 0);

                if (isRetracted()) {
                    currentState = wantedState;
                    transitioningState = IntakeTransitionState.NONE;
                }
            }

            case HOMING -> {

            }

            // Settled, so just follow the wanted state.
            case NONE -> {
                currentState = wantedState;
            }
        }
    }

    /** Runs the current state. Only called when no transition is active. */
    private void runCurrentState() {

        switch (currentState) {

            case DISABLED -> { // no surprises when the robot gets re-enabled
                pivotMotor.set(0);
                rollerMotor.set(0);
                pivotTarget = null;
            }

            case INTAKE -> { // to reach this, we know the intake is already deployed
                holdPivot();
                rollerMotor.set(IntakeConstants.INTAKE_ROLLER_SPEED);
            }

            case OUTTAKE -> { // to reach this, we know the intake is already deployed
                holdPivot();
                rollerMotor.set(-IntakeConstants.INTAKE_ROLLER_SPEED);
            }

            case IDLE -> { // rollers off, pivot stays where it is
                holdPivot();
                rollerMotor.set(0);
            }

            case HOME -> {
            }

            case JOSTLE -> {
            }
        }
    }

    /** Keeps the pivot at its last commanded position instead of letting it go limp. */
    private void holdPivot() {
        if (pivotTarget != null) {
            pivotMotor.setPosition(pivotTarget, 0);
        } else {
            pivotMotor.set(0);
        }
    }

    @Override
    public void periodic() {
        pivotMotor.periodicUpdateLogger();
        rollerMotor.periodicUpdateLogger();

        handleTransitions();

        if (transitioningState == IntakeTransitionState.NONE) {
            runCurrentState();
        }

        Logger.recordOutput("Intake/CurrentState", currentState);
        Logger.recordOutput("Intake/WantedState", wantedState);
        Logger.recordOutput("Intake/TransitioningState", transitioningState);
        Logger.recordOutput("Intake/PivotPosition", pivotMotor.getPosition());
    }
}
