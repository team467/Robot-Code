package first.robot.mechanisms.intake;

import static org.wpilib.units.Units.Seconds;

import first.robot.util.tunable.Tunable;
import org.wpilib.units.measure.Time;

@Tunable
public final class IntakeConstants {
  public static final int EXTEND_LIMIT_ID = 0;
  public static final int EXTEND_CURRENT_LIMIT = 30;
  public static final double ROLLER_CURRENT_LIMIT = 45;

  public static double EXTEND_POS = -13;
  public static double FUNNEL_POS = -10;
  public static double COLLAPSE_POS = 4.0;
  public static double SHAKE_POS_OFFSET = 1;
  public static double POSITION_TOLERANCE = 7;
  public static double SAFETY_TOLERANCE = 2;

  public static double SLOW_VOLTS = 2.1;
  public static double MANUAL_EXTEND_VOLTS = 4;

  public static Time SLOW_COLLAPSE_TIMEOUT = Seconds.of(6.0);
  public static Time SHAKE_SWING_TIMEOUT = Seconds.of(1.0);

  public static double PID_P = 0.046;
  public static double PID_I = 0.000004;
  public static double PID_D = 0.00001;

  public static double ROLLER_INTAKE_VOLTS = 6.0;
  public static double ROLLER_OUTTAKE_VOLTS = -6.0;

  private IntakeConstants() {}
}
