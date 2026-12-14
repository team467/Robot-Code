package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.constants.FieldConstants;
import first.robot.mechanisms.vision.VisionConstants;
import first.robot.util.FieldFrame;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;

class FieldConstantsTest {
  @Test
  void theTagLayoutIsMeasuredFromTheFieldCentre() {
    Pose3d hubFaceTag = VisionConstants.APRIL_TAG_LAYOUT.getTagPose(26).orElseThrow();
    assertEquals(FieldConstants.Hub.NEAR_FACE.getX(), hubFaceTag.getX(), 1e-6);
    assertEquals(FieldConstants.Hub.NEAR_FACE.getY(), hubFaceTag.getY(), 1e-6);
    Pose3d redFaceTag = VisionConstants.APRIL_TAG_LAYOUT.getTagPose(10).orElseThrow();
    assertEquals(-hubFaceTag.getX(), redFaceTag.getX(), 1e-3);
  }

  @Test
  void blueCornerPosesConvertToCentreAndBack() {
    Pose2d corner = new Pose2d(0.0, 0.0, Rotation2d.CCW_PI_2);
    Pose2d centre = FieldFrame.fromBlueCorner(corner);
    assertEquals(-FieldConstants.FIELD_LENGTH / 2.0, centre.getX(), 1e-9);
    assertEquals(-FieldConstants.FIELD_WIDTH / 2.0, centre.getY(), 1e-9);
    assertEquals(corner, FieldFrame.toBlueCorner(centre));
  }

  @Test
  void passTargetIsTheOneOnTheRobotsSide() {
    assertEquals(
        FieldConstants.Pass.LEFT_TARGET,
        FieldConstants.passTarget(new Pose2d(0.7, 3.0, Rotation2d.ZERO)));
    assertEquals(
        FieldConstants.Pass.RIGHT_TARGET,
        FieldConstants.passTarget(new Pose2d(0.7, -3.0, Rotation2d.ZERO)));
  }
}
