package first.robot.mechanisms.tank;

import first.robot.util.tunable.Tunable;

@Tunable
public final class TankConstants {
  public static final boolean LEFT_INVERTED = false;
  public static final boolean RIGHT_INVERTED = true;
  public static final boolean LEFT_MOTOR_2_OPPOSES_MOTOR_1 = false;
  public static final boolean RIGHT_MOTOR_2_OPPOSES_MOTOR_1 = false;
  public static final int CURRENT_LIMIT = 40;

  public static final double GEAR_RATIO = 8.45;
  public static final double WHEEL_RADIUS_METERS = 0.0762;
  public static final double TRACK_WIDTH_METERS = 0.6;

  public static double MAX_VOLTS = 12.0;

  public static final double SIM_MAX_SPEED_METERS_PER_SEC = 4.0;

  private TankConstants() {}
}
