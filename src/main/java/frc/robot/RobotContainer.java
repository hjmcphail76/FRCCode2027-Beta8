// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.XboxController;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import frc.robot.autonomous.AutomomousManager;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.constants.TunerConstants;
import frc.robot.subsystems.drive.gyro.GyroIO;
import frc.robot.subsystems.drive.gyro.GyroIOPigeon2;
import frc.robot.subsystems.drive.module.ModuleIO;
import frc.robot.subsystems.drive.module.ModuleIOSim;
// import frc.robot.subsystems.drive.module.ModuleIOSpark;
import frc.robot.subsystems.drive.module.ModuleIOTalonFX;
import frc.robot.subsystems.sheriff_scanner.LidarIO;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {

  private Drive drive;
  private LidarIO lidar;

  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final AutomomousManager automomousManager = new AutomomousManager(drive);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    lidar = new LidarIO() {}; // Lidar DISABLED (dummy IO)

    switch (RobotConstants.currentMode) {
      case REAL:
        drive =
            switch (RobotConstants.robot) {
              case COMP -> drive =
                  new Drive(
                      new GyroIOPigeon2(),
                      lidar,
                      new ModuleIOTalonFX(TunerConstants.FrontLeft),
                      new ModuleIOTalonFX(TunerConstants.FrontRight),
                      new ModuleIOTalonFX(TunerConstants.BackLeft),
                      new ModuleIOTalonFX(TunerConstants.BackRight));
                // case ALPHA ->
                // new Drive(

                // new GyroIONavX(),
                // new ModuleIOSpark(AlphaConstants.FL),
                // new ModuleIOSpark(AlphaConstants.FR),
                // new ModuleIOSpark(AlphaConstants.BL),
                // new ModuleIOSpark(AlphaConstants.BR));
                // };
                // break;

              default -> drive =
                  new Drive(
                      new GyroIOPigeon2(),
                      lidar,
                      new ModuleIOTalonFX(TunerConstants.FrontLeft),
                      new ModuleIOTalonFX(TunerConstants.FrontRight),
                      new ModuleIOTalonFX(TunerConstants.BackLeft),
                      new ModuleIOTalonFX(TunerConstants.BackRight));
            };

      case SIM:
        // ModuleIOSim only needs inertia and gear ratios from SwerveModuleConstants,
        // so TunerConstants works for both bots unless you build alpha equivalents
        drive =
            new Drive(
                new GyroIO() {},
                lidar,
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        break;

      default:
        // Replay: the config must match the robot the log came from
        drive =
            new Drive(
                new GyroIO() {},
                new LidarIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then passing it to a {@link
   * org.wpilib.command2.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Switch to X pattern when X button is pressed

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
