
package frc.robot.subsystems.intake;

import org.wpilib.command2.SubsystemBase;

import frc.robot.subsystems.intake.IntakeConstants.IntakeState;
import frc.robot.subsystems.intake.IntakeConstants.IntakeTransition;

public class Intake extends SubsystemBase {

    private final IntakeIO io;

    private IntakeState currentState = IntakeState.DISABLED;
    private IntakeState desiredState = IntakeState.DISABLED;

    private IntakeTransition transitioningState = IntakeTransition.NONE;

    public Intake(IntakeIO io) {
        this.io = io;
    }

    public void setDesiredState(IntakeState state) {
        desiredState = state;
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    public boolean atState(IntakeState state) {
        return currentState == state
                && transitioningState == IntakeTransition.NONE;
    }

    private void handleTransitions() {

        // Determine which transition is necessary
        if (transitioningState == IntakeTransition.NONE) {

            if (desiredState == IntakeState.INTAKE || desiredState == IntakeState.OUTTAKE) { //If we need to intake or outtake, must drop the intake first
                transitioningState = IntakeTransition.DEPLOYING;
            }
        }

        //Actually handle the transition
        switch (transitioningState) {

            case DEPLOYING -> {
                io.setDeploymentAngle(75.0);

                if (Math.abs(io.getDeploymentAngle() - 75.0) < 2.0) {
                    currentState = desiredState;
                    transitioningState = IntakeTransition.NONE;
                }
            }

            case RETRACTING -> {
                io.setDeploymentAngle(0.0);

                if (Math.abs(io.getDeploymentAngle()) < 2.0) {
                    currentState = desiredState;
                    transitioningState = IntakeTransition.NONE;
                }
            }

            case HOMING -> {

            }

            case NONE -> {

            }
        }
    }

    private void runCurrentState() {

        switch (currentState) {

            case DISABLED -> {// no suprises when the robot gets reenabled
                io.setSpeed(0.0);
            }

            case INTAKE -> { // to reach this, we know the intake is already deployed
                io.setSpeed(IntakeConstants.INTAKE_SPEED);
            }

            case OUTTAKE -> { // to reach this, we know the intake is already deployed
                io.setSpeed(-IntakeConstants.INTAKE_SPEED);
            }

            default -> {
                io.setSpeed(0.0);
            }
        }
    }

    @Override
    public void periodic() {
        io.periodic();

        if (currentState != desiredState
                || transitioningState != IntakeTransition.NONE) {

            handleTransitions();

        } else {
            runCurrentState();
        }
    }
}
