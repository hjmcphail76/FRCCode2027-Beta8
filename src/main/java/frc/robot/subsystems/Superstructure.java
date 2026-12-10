package frc.robot.subsystems;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;

import frc.robot.subsystems.drive.Drive;

public class Superstructure extends SubsystemBase {

    public enum State { DISABLED, HOME }

    private State currentState = State.DISABLED;
    private State desiredState = State.DISABLED;

    private final Drive drive;

    public Superstructure(Drive drive) {
        this.drive = drive;
    }

    public void setDesiredState(State state) { desiredState = state; }
    public State getState() { return currentState; }
    public boolean atState(State state) { return currentState == state; }

    public void periodic() {

        if (RobotState.isDisabled()) {
            desiredState = State.DISABLED;
        }

        // Transitions
        if (currentState != desiredState) {
            switch (desiredState) {
                case DISABLED -> { /* zero/stop requests */ }
                case HOME -> { /* entry actions */ }
            }
            // If entry needs to wait on subsystems, only commit once they're ready
            currentState = desiredState;
        }

        // Run the current state
        switch (currentState) {
            case DISABLED -> { }
            case HOME -> { }
        }

        Logger.recordOutput("Superstructure/State", currentState);
        Logger.recordOutput("Superstructure/Desired", desiredState);
    }
}