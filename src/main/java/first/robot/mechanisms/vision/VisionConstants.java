package first.robot.mechanisms.vision;

import first.robot.util.tunable.Tunable;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

@Tunable
public final class VisionConstants {
  public static final Field APRIL_TAG_LAYOUT = centerOrigin(Fields.FRC_2026_REBUILT_WELDED);

  private static Field centerOrigin(Fields which) {
    Field field = Field.loadField(which);
    field.setOrigin(
        new Pose3d(
            new Translation3d(field.getFieldLength() / 2.0, field.getFieldWidth() / 2.0, 0.0),
            new Rotation3d()));
    return field;
  }

  public static final String CAMERA2_NAME = "camera_2";

  private static final Rotation3d ROTATION_CORRECTION = new Rotation3d(0, 0, Math.PI / 2);

  public static final Transform3d ROBOT_TO_CAMERA2 =
      new Transform3d(
          new Translation3d(
                  Units.inchesToMeters(11.425),
                  Units.inchesToMeters(-2.361),
                  Units.inchesToMeters(20.5805))
              .rotateBy(ROTATION_CORRECTION),
          new Rotation3d(
              Units.degreesToRadians(0), Units.degreesToRadians(-30), Units.degreesToRadians(0)));

  public static double MAX_AMBIGUITY = 0.3;
  public static double MAX_Z_ERROR = 0.75;

  public static double LINEAR_STD_DEV_BASELINE = 0.15;
  public static double ANGULAR_STD_DEV_BASELINE = 0.25;

  public static final double[] CAMERA_STD_DEV_FACTORS =
      new double[] {
        1.0, 1.0, 1.0,
      };

  private VisionConstants() {}
}
