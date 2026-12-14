package first.robot.mechanisms.rollers;

import first.robot.util.tunable.Tunable;

@Tunable
public final class RollersConstants {
  public static final boolean MOTOR_INVERTED = false;
  public static final int CURRENT_LIMIT = 45;
  public static final double GEAR_RATIO = 1.0;

  public static double RUN_VOLTS = 6.0;

  private RollersConstants() {}
}
