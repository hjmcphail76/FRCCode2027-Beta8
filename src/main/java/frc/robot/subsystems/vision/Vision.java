package frc.robot.subsystems.vision;

import org.wpilib.framework.RobotBase;
import org.wpilib.command2.SubsystemBase;
import frc.robot.RobotConstants;
import frc.robot.subsystems.CowboyCoordinator;
import frc.robot.subsystems.vision.VisionConstants.AprilTagCameraConfig;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.photonvision.simulation.VisionSystemSim;

public class Vision extends SubsystemBase {
  public static VisionSystemSim visionSim;

  public static record AprilTagCamera(
      AprilTagCameraIO io,
      AprilTagIOInputsAutoLogged inputs,
      VisionConstants.VisionSource source) {
  }

  public List<AprilTagCamera> aprilTagCameras = new ArrayList<>();

  public Vision() {
    for (AprilTagCameraConfig config : VisionConstants.CAMERA_CONFIGS) {
      AprilTagCameraIO io;

      switch (RobotConstants.currentMode) {
        case REAL:

          io = new AprilTagCameraIOPhoton(config.source());

          break;
        case SIM:
          io = new AprilTagCameraIOPhotonSim(config.source(), config.simConfig());

          break;
        case REPLAY:
        default:
          io = new AprilTagCameraIO() {
          };
          break;
      }

      aprilTagCameras.add(
          new AprilTagCamera(io, new AprilTagIOInputsAutoLogged(), config.source()));
    }
  }

  @Override
  public void periodic() {
    if (RobotBase.isSimulation()) {
      VisionConstants.aprilTagSim.get().update(CowboyCoordinator.getCurrentRobotPose());
    }
    for (AprilTagCamera camera : aprilTagCameras) {
      camera.io.updateInputs(camera.inputs);
      Logger.processInputs("VisionSubsystem/" + camera.source.name(), camera.inputs);
    }
  }
}
