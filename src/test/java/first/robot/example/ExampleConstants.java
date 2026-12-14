package first.robot.example;

import first.robot.util.tunable.Tunable;

@Tunable
public final class ExampleConstants {
  public static final boolean MOTOR_INVERTED = false;
  public static final int CURRENT_LIMIT = 30;

  public static double RUN_VOLTS = 6.0;

  public static final double POSITION_KP = 0.1;
  public static final double POSITION_KD = 0.0;
  public static double POSITION_TOLERANCE = 0.5;

  private ExampleConstants() {}
}
