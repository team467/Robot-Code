package first.robot.mechanisms.shooter;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import first.robot.Schematic;
import first.robot.util.tunable.Tunable;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;

@Tunable
public final class ShooterConstants {
  public static final CANPort CAN_PORT = Schematic.CAN_PORT;

  public static final double ENCODER_POSITION_CONVERSION = 1;
  public static final double ENCODER_VELOCITY_CONVERSION = (2 * Math.PI) / 60;
  public static final double SHOOTER_WHEEL_GEAR_RATIO = 3.5;

  public static final double VOLTAGE_COMPENSATION = 12.0;
  public static final double MAX_VOLTAGE = 12.0;
  public static final int CURRENT_LIMIT = 35;
  public static final IdleMode IDLE_MODE = IdleMode.kCoast;

  public static final Transform2d SHOOTER_OFFSET_FROM_ROBOT_CENTER =
      new Transform2d(new Translation2d(-0.1585, 0.0), new Rotation2d(0.0));

  public static double RPM_CURVE_A = 25.30184;
  public static double RPM_CURVE_B = -65.12642;
  public static double RPM_CURVE_C = 1001.70713;
  public static double MAX_SETPOINT_RPM = 1550;
  public static double CLOSE_HUB_SHOOTER_RPM = 1100;

  public static double AIR_TIME_PER_METER = 0.0617;
  public static double AIR_TIME_BASE = 0.872;

  public static double KS = 0.2723;
  public static double KV = 0.0662;
  public static double FF_SCALAR = 1;

  public static final double KA = 0.028853;

  public static double TOLERANCE_RPM = 100;
  public static double READY_MIN_FRACTION = 0.85;
  public static double SETTLED_ACCEL = 20.0;
  public static double SETTLED_TIME = 0.2;

  public static double FEED_SPINUP_TIMEOUT = 1.0;

  private ShooterConstants() {}
}
