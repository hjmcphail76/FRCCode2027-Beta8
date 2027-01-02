// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.duewestrobotics.motors.MotorFactory;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.autonomous.AutomomousManager;
import frc.robot.subsystems.CowboyCoordinator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.constants.TunerConstants;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOPigeon2;
import frc.robot.subsystems.drive.module.ModuleIO;
import frc.robot.subsystems.drive.module.ModuleIOSim;
import frc.robot.subsystems.drive.module.ModuleIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeConstants;
import frc.robot.subsystems.vision.Vision;

public class RobotContainer {

  private CowboyCoordinator coordinator;

  private Drive drive;
  private Vision vision;
  private Intake intake;

  private final CommandXboxController driverController = new CommandXboxController(
      RobotConstants.DRIVER_CONTROLLER_DS_PORT);

  private final AutomomousManager automomousManager;

  public RobotContainer() {
    switch (RobotConstants.currentMode) {
      case REAL:
        switch (RobotConstants.robot) {
          case COMP:
            drive = new Drive(new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

            intake = new Intake(
                MotorFactory.createTalonFX("Intake-Pivot",
                    "Intake",
                    IntakeConstants.INTAKE_SUBSYSTEM_CAN_PORT,
                    IntakeConstants.DEPLOYMENT_MOTOR_CAN_ID, false),
                MotorFactory.createTalonFX(
                    "Intake-Roller",
                    "Intake",
                    IntakeConstants.INTAKE_SUBSYSTEM_CAN_PORT,
                    IntakeConstants.ROLLER_MOTOR_CAN_ID, false));
            
            vision = new Vision();
            break;

          case ALPHA:
            drive = new Drive(new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));
            break;

          case TEST_BOARD:
            drive = new Drive(
                new GyroIO() {
                },
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));

            intake = new Intake(
                MotorFactory.createTwoStateModeledSimMotor(
                    "Intake-Pivot",
                    "Intake",
                    Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX44(1), 1, 32),
                    DCMotor.getKrakenX44(1)),

                MotorFactory.createTalonFX("Intake-Roller",
                    "Intake",
                    IntakeConstants.INTAKE_SUBSYSTEM_CAN_PORT,
                    IntakeConstants.ROLLER_MOTOR_CAN_ID,
                    false));
            break;
        }
        break;

      case SIM:
        drive = new Drive(
            new GyroIO() {
            },
            new ModuleIOSim(TunerConstants.FrontLeft),
            new ModuleIOSim(TunerConstants.FrontRight),
            new ModuleIOSim(TunerConstants.BackLeft),
            new ModuleIOSim(TunerConstants.BackRight));

        intake = new Intake(
            MotorFactory.createTwoStateModeledSimMotor(
                "Intake-Pivot",
                "Intake",
                Models.singleJointedArmFromPhysicalConstants(DCMotor.getKrakenX44(1), 1, 32),
                DCMotor.getKrakenX44(1)),
            MotorFactory.createOneStateModeledSimMotor(
                "Intake-Roller",
                "Intake",
                Models.flywheelFromPhysicalConstants(DCMotor.getKrakenX44(1), 1, 5),
                DCMotor.getKrakenX44(1)));
        break;

      default:
        // Replay: the config must match the robot the log came from
        drive = new Drive(
            new GyroIO() {
            },
            new ModuleIO() {
            },
            new ModuleIO() {
            },
            new ModuleIO() {
            },
            new ModuleIO() {
            });
        break;

    }

    automomousManager = new AutomomousManager(drive);

    coordinator = new CowboyCoordinator(drive, intake);

    configureButtonBindings();
  }

  private void configureButtonBindings() {
    drive.setTeleopDriveJoystickAxisSuppliers(
        () -> -driverController.getLeftY(),
        () -> -driverController.getLeftX(),
        () -> -driverController.getRightX());

    driverController.a()
        .onTrue(Commands.runOnce(() -> coordinator.setWantedState(CowboyCoordinator.WantedState.INTAKE)))
        .onFalse(Commands.runOnce(() -> coordinator.setWantedState(CowboyCoordinator.WantedState.IDLE)));

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return automomousManager.getAutonomousCommand();
  }
}
