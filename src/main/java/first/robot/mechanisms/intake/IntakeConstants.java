package first.robot.mechanisms.intake;

import first.robot.util.tunable.Tunable;

@Tunable
public final class IntakeConstants {
  public static final boolean MOTOR_INVERTED = false;
  public static final int CURRENT_LIMIT = 30;
  public static final double GEAR_RATIO = 1.0;

  public static double RUN_VOLTS = 3.0;

  public static final double POSITION_KP = 0.046;
  public static final double POSITION_KI = 0.000004;
  public static final double POSITION_KD = 0.00001;
  public static double POSITION_TOLERANCE = 7.0;
  public static double extendPos = -13.0;
  public static double FUNNEL_POSITION = -10.0;
  public static double COLLAPSE_POSITION = 4.0;

  private IntakeConstants() {}
}
