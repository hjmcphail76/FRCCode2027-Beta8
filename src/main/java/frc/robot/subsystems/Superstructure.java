package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.intake.IntakeConstants.IntakeState;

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
        REVERSE_INTAKE,
        HOME // Returning to homed positions for all subsystems
    }

    private enum CurrentState {
        DISABLED,
        IDLE,
        WAITING_INTAKE_SUBSYSTEM,
        INTAKING,
        REVERSE_INTAKING,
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
    switch (wantedState) {
        case DISABLED -> {
            return CurrentState.DISABLED;
        }

        case IDLE -> {
            return CurrentState.IDLE;
        }

        case INTAKE -> {
            if (intake.atState(IntakeState.INTAKE)) {
                return CurrentState.INTAKING;
            } else {
                return CurrentState.WAITING_INTAKE_SUBSYSTEM;
            }
        }

        case REVERSE_INTAKE -> {
            if (intake.atState(IntakeState.OUTTAKE)) {
                return CurrentState.REVERSE_INTAKING;
            } else {
                return CurrentState.WAITING_INTAKE_SUBSYSTEM;
            }
        }

        case HOME -> {
            return CurrentState.HOMING;
        }
    }

    // Unreachable if every WantedState is handled above, but Java requires a return
    return CurrentState.DISABLED;
}

private void applyStates() {
    switch (currentState) {
        case DISABLED -> {
            intake.setWantedState(IntakeState.DISABLED);
        }
        case IDLE -> {
            intake.setWantedState(IntakeState.IDLE);
        }
        case WAITING_INTAKE_SUBSYSTEM -> {
            // Keep commanding the intake toward the target while we wait for it
            if (wantedState == WantedState.REVERSE_INTAKE) {
                intake.setWantedState(IntakeState.OUTTAKE);
            } else {
                intake.setWantedState(IntakeState.INTAKE);
            }
        }
        case INTAKING -> {
            intake.setWantedState(IntakeState.INTAKE);
            // anything that should only run once the intake is deployed goes here
        }
        case REVERSE_INTAKING -> {
            intake.setWantedState(IntakeState.OUTTAKE);
        }
        case HOMING -> {
            intake.setWantedState(IntakeState.HOME);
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
