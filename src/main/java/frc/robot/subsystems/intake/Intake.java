
package frc.robot.subsystems.intake;

import org.duewest.motors.BaseMotor;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;

import frc.robot.subsystems.intake.IntakeConstants.IntakeState;
import frc.robot.subsystems.intake.IntakeConstants.IntakeTransition;

public class Intake extends SubsystemBase {

    private final BaseMotor piviotMotor;
    private final BaseMotor rollerMotor;

    private IntakeState currentState = IntakeState.DISABLED;
    private IntakeState wantedState = IntakeState.DISABLED;

    private IntakeTransition transitioningState = IntakeTransition.NONE;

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
                && transitioningState == IntakeTransition.NONE;
    }

    private void handleTransitions() {

        // Determine which transition is necessary
        if (transitioningState == IntakeTransition.NONE) {

            if (wantedState == IntakeState.INTAKE || wantedState == IntakeState.OUTTAKE) { // If we need to intake or
                                                                                           // outtake, must drop the
                                                                                           // intake first
                transitioningState = IntakeTransition.DEPLOYING;
            }
        }

        // Actually handle the transition
        switch (transitioningState) {

            case DEPLOYING -> {
                piviotMotor.setPosition(IntakeConstants.INTAKE_DEPLOYED_ANGLE, 0);
                System.out.println("DEPLOYING");

                if (Math.abs(piviotMotor.getPosition() - IntakeConstants.INTAKE_DEPLOYED_ANGLE) < 2.5) {
                    currentState = wantedState;
                    transitioningState = IntakeTransition.NONE;
                }
            }

            case RETRACTING -> {
                piviotMotor.setPosition(IntakeConstants.INTAKE_RETRACTED_ANGLE, 0);

                if (Math.abs(piviotMotor.getPosition()) < 2.5) {
                    currentState = wantedState;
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
                piviotMotor.set(0);
                rollerMotor.set(0);
            }

            case INTAKE -> { // to reach this, we know the intake is already deployed
                rollerMotor.set(IntakeConstants.INTAKE_ROLLER_SPEED);
            }

            case OUTTAKE -> { // to reach this, we know the intake is already deployed
                rollerMotor.set(-IntakeConstants.INTAKE_ROLLER_SPEED);
            }

            default -> {
                wantedState = IntakeState.DISABLED;
            }
        }
    }

    @Override
    public void periodic() {
        piviotMotor.periodicUpdateLogger();
        rollerMotor.periodicUpdateLogger();

        Logger.recordOutput("Intake/CurrentState", currentState);
        Logger.recordOutput("Intake/WantedState", wantedState);

        if (currentState != wantedState
                || transitioningState != IntakeTransition.NONE) {

            handleTransitions();

        } else {
            runCurrentState();
        }
    }
}
