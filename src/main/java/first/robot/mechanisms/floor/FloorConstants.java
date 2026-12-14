package first.robot.mechanisms.floor;

import first.robot.util.tunable.Tunable;

@Tunable
public final class FloorConstants {
  public static final boolean MOTOR_INVERTED = false;
  public static final int CURRENT_LIMIT = 20;
  public static final double GEAR_RATIO = 1.0;

  public static double RUN_VOLTS = 9.6;

  private FloorConstants() {}
}
