package frc.robot.subsystems;

import java.util.Queue;
import java.util.concurrent.LinkedBlockingQueue;

import org.duewestrobotics.utils.TimestampedPose;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.Drive.DriveState;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants.IntakeState;

public class CowboyCoordinator extends SubsystemBase {

    private static Pose2d robotPose = new Pose2d();

    @AutoLogOutput
    public static boolean isQuestNavPoseReset = false;

    @AutoLogOutput
    private static final Queue<TimestampedPose> questMeasurements = new LinkedBlockingQueue<>(20);

    private static final Queue<TimestampedPose> aprilTagCameraMeasurements = new LinkedBlockingQueue<>(20);

    // define subsystems here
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
        AUTO_ALIGN, // prone to change
        HOME // Returning to homed positions for all subsystems
    }

    private enum CurrentState {
        DISABLED,
        IDLE,
        WAITING_INTAKE_SUBSYSTEM,
        INTAKING,
        REVERSE_INTAKING,
        ALIGNING,
        HOMING
    }

    private WantedState wantedState = WantedState.DISABLED;
    private CurrentState currentState = CurrentState.DISABLED;

    public CowboyCoordinator(Drive drive, Intake intake) {
        this.drive = drive;
        this.intake = intake;
    }

    @Override
    public void periodic() {
        robotPose = drive.getPose();

        // Disabling always drops the wanted state so nothing moves unexpectedly on
        // re-enable
        if (RobotState.isDisabled()) {
            wantedState = WantedState.DISABLED;
        } else if (wantedState == WantedState.DISABLED) {
            // Just enabled. Without this the robot stays DISABLED until a button is pressed.
            wantedState = WantedState.IDLE;
        }

        currentState = handleStateTransitions();

        Logger.recordOutput("CowboyCoordinator/CurrentState", currentState);
        Logger.recordOutput("CowboyCoordinator/WantedState", wantedState);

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

            case AUTO_ALIGN -> {
                return CurrentState.ALIGNING;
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
                drive.setWantedState(DriveState.DISABLED);
                return;
            }
            case IDLE -> {
                intake.setWantedState(IntakeState.IDLE);
                drive.setWantedState(DriveState.TELEOP_REGULAR);
                return;
            }
            case WAITING_INTAKE_SUBSYSTEM -> {
                // Keep commanding the intake toward the target while we wait for it
                if (wantedState == WantedState.REVERSE_INTAKE) {
                    intake.setWantedState(IntakeState.OUTTAKE);
                } else {
                    intake.setWantedState(IntakeState.INTAKE);
                }
                drive.setWantedState(DriveState.TELEOP_REGULAR);
                return;
            }
            case INTAKING -> {
                intake.setWantedState(IntakeState.INTAKE);
                drive.setWantedState(DriveState.TELEOP_REGULAR);
                return;
            }
            case REVERSE_INTAKING -> {
                intake.setWantedState(IntakeState.OUTTAKE);
                drive.setWantedState(DriveState.TELEOP_REGULAR);
                return;
            }
            case ALIGNING -> {
                intake.setWantedState(IntakeState.IDLE);
                drive.setWantedState(DriveState.PID_AUTO_ALIGN);
                return;
            }
            case HOMING -> {
                intake.setWantedState(IntakeState.HOME);
                drive.setWantedState(DriveState.TELEOP_REGULAR);
                return;
            }
        }

        drive.setWantedState(DriveState.TELEOP_REGULAR);

    }

    /**
     * Sets the wanted super state directly.
     */
    public void setWantedState(WantedState wantedState) {
        this.wantedState = wantedState;
    }

    // odometry queue stuff
    public static Queue<TimestampedPose> getQuestMeasurments() {
        return questMeasurements;
    }

    public static void offerQuestMeasurement(TimestampedPose observation) {
        questMeasurements.offer(observation);
    }

    public static Queue<TimestampedPose> getAprilTagCameraMeasurments() {
        return aprilTagCameraMeasurements;
    }

    public static void offerAprilTagCameraMeasurement(TimestampedPose observation) {
        aprilTagCameraMeasurements.offer(observation);
    }

    public static Pose2d getCurrentRobotPose() {
        return robotPose;
    }
}
