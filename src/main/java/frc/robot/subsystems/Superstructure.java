package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeConstants.IntakeState;

/**
 * Superstructure operates as a state machine with two layers: a
 * {@link WantedState} set by
 * commands or auto routines, and an internal {@link CurrentState} that reflects
 * what the robot
 * is actually doing each cycle. Each state drives the subsystems to their
 * appropriate behaviors.
 */
public class Superstructure extends SubsystemBase {

    private final Drive drive;
    private final Intake intake;

    /**
     * High-level states the robot can be commanded
     */
    public enum WantedState {
        DISABLED, // DS disabled, no unexpected movement should occur on reenable
        IDLE, // No current action required
        INTAKE, // Intaking at a high level
        HOME // Returning to homed positions for all subsystems
    }

    private enum CurrentState {
        DISABLED,
        IDLE,
        INTAKING,
        HOMING
    }

    private WantedState wantedState = WantedState.DISABLED;
    private CurrentState currentState = CurrentState.DISABLED;

    public Superstructure(Drive drive, Intake intake) {
        this.drive = drive;
        this.intake = intake;
    }

    @Override
    public void periodic() {
        // Disabling always drops the wanted state so nothing moves unexpectedly on
        // re-enable
        if (RobotState.isDisabled()) {
            wantedState = WantedState.DISABLED;
        }

        currentState = handleStateTransitions();

        Logger.recordOutput("Superstructure/CurrentState", currentState);
        Logger.recordOutput("Superstructure/WantedState", wantedState);

        applyStates();
    }

    private CurrentState handleStateTransitions() {
        return switch (wantedState) {
            // if we want this, we must do this first as a transition to the next state
            case DISABLED -> CurrentState.DISABLED;
            case IDLE -> CurrentState.IDLE;
            case INTAKE -> CurrentState.INTAKING;
            case HOME -> CurrentState.HOMING;
        };
    }

    private void applyStates() {
        switch (currentState) {
            case DISABLED -> {
                intake.setDesiredState(IntakeConstants.IntakeState.DISABLED);
                // disable other subsystems movement here
            }
            case IDLE -> {
                intake.setDesiredState(IntakeConstants.IntakeState.IDLE);
                // set other subsystems to idle here
            }
            case INTAKING -> {
                intake.setDesiredState(IntakeConstants.IntakeState.INTAKE);
            }
            case HOMING -> {
                intake.setDesiredState(IntakeConstants.IntakeState.HOME);
            }
        }
    }

    /**
     * Sets the wanted super state directly.
     */
    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }
}
