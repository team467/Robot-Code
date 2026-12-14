package first.robot.mechanisms.shooter;

import first.robot.util.tunable.Tunable;

@Tunable
public final class ShooterConstants {
  public static final boolean MOTOR_1_INVERTED = false;
  public static final boolean MOTOR_2_OPPOSES_MOTOR_1 = true;
  public static final boolean MOTOR_3_OPPOSES_MOTOR_1 = false;
  public static final boolean MOTOR_4_OPPOSES_MOTOR_1 = true;
  public static final int CURRENT_LIMIT = 35;
  public static final double GEAR_RATIO = 3.5;

  public static double RUN_VOLTS = 6.0;
  public static final double VOLTAGE_SLEW_RATE = 24.0;

  public static final double VELOCITY_KP = 0.00748;
  public static final double VELOCITY_KD = 0.0;
  public static double TARGET_VELOCITY = 18.33;
  public static double VELOCITY_TOLERANCE = 1.67;
  public static final double VELOCITY_SLEW_RATE = 40.0;

  public static final double FEEDFORWARD_KS = 0.2723;
  public static final double FEEDFORWARD_KV = 0.11884;

  public static final double MAX_VELOCITY = 25.83;
  public static final double SHOT_CURVE_A = 25.30184;
  public static final double SHOT_CURVE_B = -65.12642;
  public static final double SHOT_CURVE_C = 1001.70713;

  private ShooterConstants() {}
}
