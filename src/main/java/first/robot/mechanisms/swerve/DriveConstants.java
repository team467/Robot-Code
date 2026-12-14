package first.robot.mechanisms.swerve;

import static java.lang.Math.PI;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import first.robot.Schematic;
import first.robot.util.tunable.Tunable;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

@Tunable
public final class DriveConstants {
  public static final int MODULE_COUNT = 4;

  public static final double ODOMETRY_FREQUENCY = 100.0;
  public static final double TRACK_WIDTH = 0.59055;
  public static final double WHEEL_BASE = 0.5207;
  public static final double DRIVE_BASE_RADIUS = Math.hypot(TRACK_WIDTH / 2.0, WHEEL_BASE / 2.0);
  public static final Translation2d[] MODULE_TRANSLATIONS =
      new Translation2d[] {
        new Translation2d(TRACK_WIDTH / 2.0, WHEEL_BASE / 2.0),
        new Translation2d(TRACK_WIDTH / 2.0, -WHEEL_BASE / 2.0),
        new Translation2d(-TRACK_WIDTH / 2.0, WHEEL_BASE / 2.0),
        new Translation2d(-TRACK_WIDTH / 2.0, -WHEEL_BASE / 2.0)
      };

  public record ModuleHardware(
      int driveCanId, int turnCanId, int encoderCanId, Rotation2d zeroRotation) {}

  public static final ModuleHardware[] MODULES = {
    new ModuleHardware(
        Schematic.FRONT_LEFT_DRIVE_CAN_ID,
        Schematic.FRONT_LEFT_TURN_CAN_ID,
        Schematic.FRONT_LEFT_ABSOLUTE_ENCODER_CAN_ID,
        Rotation2d.fromRadians(0.126 + PI)),
    new ModuleHardware(
        Schematic.FRONT_RIGHT_DRIVE_CAN_ID,
        Schematic.FRONT_RIGHT_TURN_CAN_ID,
        Schematic.FRONT_RIGHT_ABSOLUTE_ENCODER_CAN_ID,
        Rotation2d.fromRadians(0.759 + 0.03)),
    new ModuleHardware(
        Schematic.BACK_LEFT_DRIVE_CAN_ID,
        Schematic.BACK_LEFT_TURN_CAN_ID,
        Schematic.BACK_LEFT_ABSOLUTE_ENCODER_CAN_ID,
        Rotation2d.fromRadians(-1.630)),
    new ModuleHardware(
        Schematic.BACK_RIGHT_DRIVE_CAN_ID,
        Schematic.BACK_RIGHT_TURN_CAN_ID,
        Schematic.BACK_RIGHT_ABSOLUTE_ENCODER_CAN_ID,
        Rotation2d.fromRadians(-2.072))
  };

  public static final SwerveModuleConstants.ClosedLoopOutputType DRIVE_CLOSED_LOOP_OUTPUT =
      ClosedLoopOutputType.Voltage;
  public static final int DRIVE_MOTOR_CURRENT_LIMIT = 50;
  public static final double WHEEL_RADIUS_METERS = Units.inchesToMeters(1.98);
  public static final double DRIVE_MOTOR_REDUCTION = 8.16;
  public static final DCMotor DRIVE_GEARBOX = DCMotor.getKrakenX60Foc(1);

  public static final double MAX_SPEED_METERS_PER_SEC =
      DRIVE_GEARBOX.freeSpeed / DRIVE_MOTOR_REDUCTION * WHEEL_RADIUS_METERS;

  public static double DRIVE_KP = 2.525;
  public static double DRIVE_KD = 0.0;
  public static double DRIVE_KS = 0.5;
  public static final double DRIVE_KV = 2 * PI * DRIVE_MOTOR_REDUCTION / DRIVE_GEARBOX.Kv;
  public static final double DRIVE_KA = 0.0;
  public static double DRIVE_SIM_P = 0.3;
  public static double DRIVE_SIM_D = 0.0;
  public static double DRIVE_SIM_KS = 0.0;
  public static double DRIVE_SIM_KV = 0.0789;

  public static final boolean TURN_INVERTED = false;
  public static final int TURN_MOTOR_CURRENT_LIMIT = 10;
  public static final double TURN_MOTOR_REDUCTION = 26;
  public static final DCMotor TURN_GEARBOX = DCMotor.getNEO(1);

  public static final boolean TURN_ENCODER_INVERTED = false;

  public static double TURN_KP = 12.0;
  public static double TURN_KD = 0.0;
  public static double TURN_SIM_P = 9.0;
  public static double TURN_SIM_D = 0.0;
  public static final double TURN_PID_MIN_INPUT = -PI;
  public static final double TURN_PID_MAX_INPUT = PI;

  public static double DEADBAND = 0.1;
  public static double TRANSLATION_EXPONENT = 2.0;
  public static double ROTATION_EXPONENT = 2.0;
  public static double TRANSLATION_SPEED_SCALE = 1.0;
  public static double ROTATION_SPEED_SCALE = 1.0;

  public static double HEADING_KP = 5.0;
  public static double HEADING_KD = 0.4;
  public static double HEADING_TOLERANCE_DEG = 2.0;
  public static double AIM_MIN_DISTANCE_METERS = 0.1;

  public static final double PP_TRANSLATION_KP = 14.0;
  public static final double PP_TRANSLATION_KD = 0.0;
  public static final double PP_ROTATION_KP = 7.0;
  public static final double PP_ROTATION_KD = 0.0;

  public static double DPAD_SPEED_METERS_PER_SEC = 0.5;

  public static final double FF_START_DELAY = 2.0;
  public static final double FF_RAMP_RATE = 0.1;
  public static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25;
  public static final double WHEEL_RADIUS_RAMP_RATE = 0.05;

  public static final double ROBOT_MASS_KG = 51.00;
  public static final double ROBOT_MOI = 6.883;
  public static final double WHEEL_COF = 1.2;

  public static final double ROLL_THRESHOLD = 10.0;
  public static final double PITCH_THRESHOLD = 10.0;

  private DriveConstants() {}
}
