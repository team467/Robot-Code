package first.robot.constants;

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
    public static final Translation2d BLUE_CENTER = new Translation2d(4.6255178, 4.0346376);

    public static final Translation3d INNER_CENTER_POINT =
        new Translation3d(BLUE_CENTER.getX(), BLUE_CENTER.getY(), Units.inchesToMeters(72.0));

    public static final Pose2d NEAR_FACE = new Pose2d(4.0218614, 4.0346376, Rotation2d.PI);

    private Hub() {}
  }

  public static final Pose2d BLUE_HUB_CENTER = new Pose2d(Hub.BLUE_CENTER, Rotation2d.ZERO);
  public static final Pose2d RED_HUB_CENTER =
      new Pose2d(
          FIELD_LENGTH - Hub.BLUE_CENTER.getX(),
          FIELD_WIDTH - Hub.BLUE_CENTER.getY(),
          Rotation2d.PI);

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

  private FieldConstants() {}
}
