package first.robot.mechanisms.vision;

import static first.robot.mechanisms.vision.VisionConstants.APRIL_TAG_LAYOUT;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;

public interface VisionIO {
  @AutoLog
  public static class VisionIOInputs {
    public boolean connected = false;
    public TargetObservation latestTargetObservation =
        new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int[] tagIds = new int[0];
  }

  public static record TargetObservation(Rotation2d tx, Rotation2d ty) {}

  public static record PoseObservation(
      double timestamp, Pose3d pose, double ambiguity, int tagCount, double averageTagDistance) {}

  public default void updateInputs(VisionIOInputs inputs) {}

  class Real implements VisionIO {
    protected final PhotonCamera camera;
    protected final Transform3d robotToCamera;

    public Real(String name, Transform3d robotToCamera) {
      camera = new PhotonCamera(name);
      this.robotToCamera = robotToCamera;
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
      inputs.connected = camera.isConnected();

      Set<Short> tagIds = new HashSet<>();
      List<PoseObservation> poseObservations = new ArrayList<>();
      for (var result : camera.getAllUnreadResults()) {
        if (result.hasTargets()) {
          inputs.latestTargetObservation =
              new TargetObservation(
                  Rotation2d.fromDegrees(result.getBestTarget().getYaw()),
                  Rotation2d.fromDegrees(result.getBestTarget().getPitch()));
        } else {
          inputs.latestTargetObservation = new TargetObservation(Rotation2d.ZERO, Rotation2d.ZERO);
        }

        if (result.multitagResult.isPresent()) {
          var multitagResult = result.multitagResult.get();
          Transform3d fieldToCamera = multitagResult.estimatedPose.best;
          Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
          Pose3d robotPose = new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

          double totalTagDistance = 0.0;
          for (var target : result.targets) {
            totalTagDistance += target.bestCameraToTarget.getTranslation().getNorm();
          }

          tagIds.addAll(multitagResult.fiducialIDsUsed);
          poseObservations.add(
              new PoseObservation(
                  result.getTimestampSeconds(),
                  robotPose,
                  multitagResult.estimatedPose.ambiguity,
                  multitagResult.fiducialIDsUsed.size(),
                  totalTagDistance / result.targets.size()));
        } else if (!result.targets.isEmpty()) {
          var target = result.targets.get(0);
          var tagPose = APRIL_TAG_LAYOUT.getTagPose(target.fiducialId);
          if (tagPose.isPresent()) {
            Transform3d fieldToTarget =
                new Transform3d(tagPose.get().getTranslation(), tagPose.get().getRotation());
            Transform3d cameraToTarget = target.bestCameraToTarget;
            Transform3d fieldToCamera = fieldToTarget.plus(cameraToTarget.inverse());
            Transform3d fieldToRobot = fieldToCamera.plus(robotToCamera.inverse());
            Pose3d robotPose =
                new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation());

            tagIds.add((short) target.fiducialId);
            poseObservations.add(
                new PoseObservation(
                    result.getTimestampSeconds(),
                    robotPose,
                    target.poseAmbiguity,
                    1,
                    cameraToTarget.getTranslation().getNorm()));
          }
        }
      }

      inputs.poseObservations = poseObservations.toArray(new PoseObservation[0]);
      inputs.tagIds = tagIds.stream().mapToInt(Short::intValue).toArray();
    }
  }

  class Sim extends Real {
    private static VisionSystemSim visionSim;

    private final Supplier<Pose2d> poseSupplier;
    private final boolean stepsSim;

    public Sim(String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
      super(name, robotToCamera);
      this.poseSupplier = poseSupplier;

      stepsSim = visionSim == null;
      if (stepsSim) {
        visionSim = new VisionSystemSim("main");
        visionSim.addAprilTags(APRIL_TAG_LAYOUT);
      }

      var cameraSim = new PhotonCameraSim(camera, new SimCameraProperties(), APRIL_TAG_LAYOUT);
      visionSim.addCamera(cameraSim, robotToCamera);
    }

    @Override
    public void updateInputs(VisionIOInputs inputs) {
      if (stepsSim) {
        visionSim.update(poseSupplier.get());
      }
      super.updateInputs(inputs);
    }
  }
}
