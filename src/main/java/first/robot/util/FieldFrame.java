package first.robot.util;

import static first.robot.constants.FieldConstants.FIELD_LENGTH;
import static first.robot.constants.FieldConstants.FIELD_WIDTH;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

public final class FieldFrame {
  public static final Translation2d CENTER_FROM_BLUE_CORNER =
      new Translation2d(FIELD_LENGTH / 2.0, FIELD_WIDTH / 2.0);

  private FieldFrame() {}

  public static Pose2d fromBlueCorner(Pose2d cornerPose) {
    return new Pose2d(
        cornerPose.getTranslation().minus(CENTER_FROM_BLUE_CORNER), cornerPose.getRotation());
  }

  public static Pose2d toBlueCorner(Pose2d centerPose) {
    return new Pose2d(
        centerPose.getTranslation().plus(CENTER_FROM_BLUE_CORNER), centerPose.getRotation());
  }
}
