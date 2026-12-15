package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;

public class Superstructure extends SubsystemBase {

    public enum SuperstructureState {
        DISABLED, // DS disabled, no unexpected movement should occur on reenable
        IDLE, // No current action required
        INTAKING, // Intaking at a high level
        HOME // Returning to homed positions for all subsystems
    }

    private enum SuperstructureTransition {
        NONE, // No transition is currently occurring
        INTAKING, // Transitioning to the INTAKING state
        OUTTAKING,
        HOMING_INTAKE
    }

    private SuperstructureState currentState = SuperstructureState.DISABLED;
    private SuperstructureState desiredState = SuperstructureState.DISABLED;
    private SuperstructureTransition transitioningState = SuperstructureTransition.NONE;

    private final Drive drive;
    private final Intake intake;

    public Superstructure(Drive drive, Intake intake) {
        this.drive = drive;
        this.intake = intake;
    }

    public void setDesiredState(SuperstructureState state) {
        desiredState = state;
    }

    public SuperstructureState getCurrentState() {
        return currentState;
    }

    public boolean atState(SuperstructureState state) {
        return currentState == state
                && transitioningState == SuperstructureTransition.NONE;
    }

    private void handleTransitions() {

        // Determine which transition is necessary
        if (transitioningState == SuperstructureTransition.NONE) {

            if (desiredState == SuperstructureState.INTAKING || desiredState == SuperstructureState.HOME) { // If we
                                                                                                            // need to
                                                                                                            // intake or
                                                                                                            // home,
                                                                                                            // must drop
                                                                                                            // the
                                                                                                            // intake
                                                                                                            // first
                transitioningState = SuperstructureTransition.INTAKING;
            }
        }

        // Actually handle the transition
        switch (transitioningState) {

            case SuperstructureTransition.INTAKING -> {
                intake.setDesiredState(IntakeConstants.IntakeState.INTAKE);

                if (intake.atState(IntakeConstants.IntakeState.INTAKE)) {
                    currentState = desiredState;
                    transitioningState = SuperstructureTransition.NONE;
                }
            }

            case SuperstructureTransition.OUTTAKING -> {
                intake.setDesiredState(IntakeConstants.IntakeState.OUTTAKE);

                if (intake.atState(IntakeConstants.IntakeState.OUTTAKE)) {
                    currentState = desiredState;
                    transitioningState = SuperstructureTransition.NONE;
                }
            }

            case SuperstructureTransition.HOMING_INTAKE -> {
                intake.setDesiredState(IntakeConstants.IntakeState.HOME);

                if (intake.atState(IntakeConstants.IntakeState.HOME)) {
                    currentState = desiredState;
                    transitioningState = SuperstructureTransition.NONE;
                }
            }

            case SuperstructureTransition.NONE -> {

            }
        }
    }

    private void runCurrentState() {

        switch (currentState) {

            
        }
    }

    public void periodic() {
        if (RobotState.isDisabled()) {
            desiredState = SuperstructureState.DISABLED;
        }

        if (currentState != desiredState)
            handleTransitions();
        else
            runCurrentState();

        Logger.recordOutput("Superstructure/State", currentState);
        Logger.recordOutput("Superstructure/Desired", desiredState);
    }
}