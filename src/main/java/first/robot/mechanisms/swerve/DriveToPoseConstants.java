package first.robot.mechanisms.swerve;

import first.robot.Constants;
import first.robot.util.tunable.Tunable;
import org.wpilib.math.util.Units;

@Tunable
public final class DriveToPoseConstants {
  public static double DRIVE_KP = 2.5;
  public static double DRIVE_KD = 0.0;
  public static double DRIVE_MAX_VELOCITY = Units.inchesToMeters(85);
  public static double DRIVE_MAX_ACCELERATION = Units.inchesToMeters(450.0);
  public static double DRIVE_TOLERANCE = 0.01;

  public static double THETA_KP = 3.0;
  public static double THETA_KD = 0.01;
  public static double THETA_MAX_VELOCITY = Units.degreesToRadians(360.0);
  public static double THETA_MAX_ACCELERATION = Units.degreesToRadians(720.0);

  public static double THETA_TOLERANCE =
      Units.degreesToRadians(
          Constants.getRobot() == Constants.RobotType.ROBOT_2026_COMP ? 0.2 : 1.0);

  private DriveToPoseConstants() {}
}
