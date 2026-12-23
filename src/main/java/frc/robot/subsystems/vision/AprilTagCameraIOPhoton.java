package frc.robot.subsystems.vision;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;

import frc.robot.subsystems.CowboyCoordinator;
import frc.robot.subsystems.vision.VisionConstants.VisionSource;

import java.util.List;
import java.util.Optional;

import org.duewestrobotics.utils.CowboyUtils;
import org.duewestrobotics.utils.TimestampedPose;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class AprilTagCameraIOPhoton implements AprilTagCameraIO {
  public PhotonCamera photonCamera;
  public PhotonPoseEstimator photonPoseEstimator;

  public AprilTagCameraIOPhoton(VisionSource source) {
    photonCamera = new PhotonCamera(source.name());

    photonPoseEstimator = new PhotonPoseEstimator(
        VisionConstants.fieldLayout,
        source.robotToCamera());

  }

  @Override
  public void updateInputs(AprilTagIOInputs inputs) {
    inputs.mounting = photonPoseEstimator.getRobotToCameraTransform();
    inputs.connected = photonCamera.isConnected();

    List<PhotonPipelineResult>  results = photonCamera.getAllUnreadResults(); //calling this once drains the queue

    inputs.targetIDs = results.stream()
        .flatMap(r -> r.getTargets().stream())
        .mapToInt(PhotonTrackedTarget::getFiducialId)
        .distinct()
        .toArray();

    inputs.hasTargets = results.get(0).getTargets().size()>0;

    if (!results.isEmpty()) {
      try {

        if (results.size() > 0) {
          for (PhotonPipelineResult result : results) {
            if (result.hasTargets()) {
              PhotonTrackedTarget target = result.getBestTarget();

              inputs.bestTargetArea = target.getArea();

              Optional<EstimatedRobotPose> estimatedRobotPose = photonPoseEstimator.estimateCoprocMultiTagPose(result);
              estimatedRobotPose.ifPresent(
                  est -> {
                    Pose2d pose = estimatedRobotPose.get().estimatedPose.toPose2d();
                    inputs.pose = pose;
                    CowboyCoordinator.offerAprilTagCameraMeasurement(
                        new TimestampedPose(pose, estimatedRobotPose.get().timestampSeconds));
                  });
            }
          }
        }
      } catch (Exception e) {
        e.printStackTrace();
      }
    }
  }

  @Override
  public List<PhotonPipelineResult> getResult() {

    return photonCamera.getAllUnreadResults();
  }

  @Override
  public boolean isCameraConnected() {
    return photonCamera.isConnected();
  }

  @Override
  public PhotonTrackedTarget getBestTarget() {
    return getResult().get(0).getBestTarget();
  }

  @Override
  public double getBestTargetYaw() {
    return getBestTarget().getYaw();
  }

  @Override
  public void setCameraTransformOffset(Transform3d offset) {
    photonPoseEstimator.setRobotToCameraTransform(offset);
  }
}
