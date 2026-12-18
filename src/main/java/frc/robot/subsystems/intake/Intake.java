
package frc.robot.subsystems.intake;

import org.duewest.motors.BaseMotor;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.WaitCommand;

import frc.robot.subsystems.intake.IntakeConstants.IntakeState;
import frc.robot.subsystems.intake.IntakeConstants.IntakeTransitionState;

public class Intake extends SubsystemBase {

    private final BaseMotor piviotMotor;
    private final BaseMotor rollerMotor;

    private IntakeState currentState = IntakeState.DISABLED;
    private IntakeState wantedState = IntakeState.DISABLED;

    private IntakeTransitionState transitioningState = IntakeTransitionState.NONE;

    public Intake(BaseMotor piviotMotor, BaseMotor rollerMotor) {
        this.piviotMotor = piviotMotor;
        this.rollerMotor = rollerMotor;
    }

    public void setWantedState(IntakeState state) {
        wantedState = state;
    }

    public IntakeState getCurrentState() {
        return currentState;
    }

    public boolean atState(IntakeState state) {
        return currentState == state
                && transitioningState == IntakeTransitionState.NONE;
    }

    private void handleTransitions() {

        // Determine which transition is necessary
        if (transitioningState == IntakeTransitionState.NONE) {

            if (wantedState == IntakeState.INTAKE || wantedState == IntakeState.OUTTAKE) { // If we need to intake or
                                                                                           // outtake, must drop the
                                                                                           // intake first
                transitioningState = IntakeTransitionState.DEPLOYING;
            }
        }

        // Actually handle the transition
        switch (transitioningState) {

            case DEPLOYING -> {
                piviotMotor.setPosition(IntakeConstants.INTAKE_DEPLOYED_POSITION, 0);
                System.out.println(piviotMotor.getAppliedVoltage());

                if (Math.abs(piviotMotor.getPosition() - IntakeConstants.INTAKE_DEPLOYED_POSITION) < 2.5) {
                    currentState = wantedState;
                    transitioningState = IntakeTransitionState.NONE;
                }
            }

            case RETRACTING -> {
                piviotMotor.setPosition(IntakeConstants.INTAKE_RETRACTED_POSITION, 0);

                if (Math.abs(piviotMotor.getPosition()) < 2.5) {
                    currentState = wantedState;
                    transitioningState = IntakeTransitionState.NONE;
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
                piviotMotor.set(0);
                rollerMotor.set(0);
            }

            case INTAKE -> { // to reach this, we know the intake is already deployed
                rollerMotor.set(IntakeConstants.INTAKE_ROLLER_SPEED);
            }

            case OUTTAKE -> { // to reach this, we know the intake is already deployed
                rollerMotor.set(-IntakeConstants.INTAKE_ROLLER_SPEED);
            }
            case HOME -> {
            }
            case IDLE -> {
                piviotMotor.set(0);
                rollerMotor.set(0);
            }
            case JOSTLE -> {
            }
            default -> {
            }
        }
    }

    @Override
    public void periodic() {
        piviotMotor.periodicUpdateLogger();
        rollerMotor.periodicUpdateLogger();

        Logger.recordOutput("Intake/CurrentState", currentState);
        Logger.recordOutput("Intake/WantedState", wantedState);
        Logger.recordOutput("Intake/TransitioningState", transitioningState);

        if (wantedState.equals(IntakeState.IDLE)) {
            transitioningState = IntakeTransitionState.NONE;
        }

        if (currentState != wantedState
                || transitioningState != IntakeTransitionState.NONE) {

            handleTransitions();

        } else {
            runCurrentState();
        }
    }
}
