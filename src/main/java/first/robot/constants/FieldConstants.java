package first.robot.constants;

import first.robot.util.AllianceFlipUtil;
import java.util.Optional;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

public final class FieldConstants {
  public static final double FIELD_LENGTH = 16.541;
  public static final double FIELD_WIDTH = 8.069;

  public static final class Hub {
    public static final Translation2d BLUE_CENTER = new Translation2d(-3.6449822, 0.0001376);

    public static final Translation3d INNER_CENTER_POINT =
        new Translation3d(BLUE_CENTER.getX(), BLUE_CENTER.getY(), Units.inchesToMeters(72.0));

    public static final Pose2d NEAR_FACE = new Pose2d(-4.2486386, 0.0001376, Rotation2d.PI);

    public static final Pose2d SAFE_CLOSE = new Pose2d(-5.249, 0.000, Rotation2d.ZERO);

    private Hub() {}
  }

  public static final class Pass {
    public static final Pose2d RIGHT_TARGET = new Pose2d(-6.271, -2.035, Rotation2d.ZERO);
    public static final Pose2d LEFT_TARGET = new Pose2d(-6.271, 2.035, Rotation2d.ZERO);

    private Pass() {}
  }

  public static final Pose2d BLUE_HUB_CENTER = new Pose2d(Hub.BLUE_CENTER, Rotation2d.ZERO);
  public static final Pose2d RED_HUB_CENTER =
      new Pose2d(-Hub.BLUE_CENTER.getX(), -Hub.BLUE_CENTER.getY(), Rotation2d.PI);

  public static Optional<Pose2d> targetHub() {
    return MatchState.getAlliance()
        .map(
            a -> {
              return switch (a) {
                case RED -> RED_HUB_CENTER;
                case BLUE -> BLUE_HUB_CENTER;
              };
            });
  }

  public static Pose2d safeCloseHub() {
    return AllianceFlipUtil.apply(Hub.SAFE_CLOSE);
  }

  public static Pose2d passTarget(Pose2d robot) {
    Pose2d left = AllianceFlipUtil.apply(Pass.LEFT_TARGET);
    Pose2d right = AllianceFlipUtil.apply(Pass.RIGHT_TARGET);
    return Math.abs(robot.getY() - left.getY()) <= Math.abs(robot.getY() - right.getY())
        ? left
        : right;
  }

  private FieldConstants() {}
}
