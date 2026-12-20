package frc.robot.subsystems.shooter;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;

import frc.lib.motors.MotorConfig;
import frc.lib.utils.Tunable;
import frc.robot.Schematic;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;

@Tunable
public final class ShooterConstants {

  public static Current CURRENT_LIMIT = Amps.of(35);

  // motor spins 3.5x the wheel. all the rpm numbers below are wheel rpm
  private static final double GEAR_RATIO = 3.5;

  // these got characterized in volts per wheel rad/s on the 2026 code, but revlib 2027 closed loop
  // runs on the spark in motor RPM so convert
  private static final double WHEEL_RAD_PER_SEC_PER_MOTOR_RPM = 2 * Math.PI / 60.0 / GEAR_RATIO;
  public static double KS = 0.2723;
  public static double KV = 0.0662 * WHEEL_RAD_PER_SEC_PER_MOTOR_RPM;
  public static double KA = 0.028853 * WHEEL_RAD_PER_SEC_PER_MOTOR_RPM;
  public static double KP = 0.0;

  public static AngularVelocity TOLERANCE = RPM.of(100);
  public static AngularVelocity CLOSE_HUB_SHOOTER_RPM = RPM.of(1100);
  public static AngularVelocity MAX_RPM = RPM.of(1550);

  public static Transform2d kShooterOffsetFromRobotCenter =
      new Transform2d(new Translation2d(-0.1585, 0.0), new Rotation2d(0.0));

  /**
   * Bottom left is the leader, everything else follows. Setpoints and tolerance are wheel RPM, the
   * motor class does the gear ratio.
   */
  static MotorConfig motor() {
    return new MotorConfig("Flywheel", Schematic.shooterBottomLeftMotorCanId)
        .currentLimit(CURRENT_LIMIT)
        .gearRatio(GEAR_RATIO)
        .pid(KP, 0.0, 0.0)
        .feedforward(KS, KV, KA)
        .velocityTolerance(TOLERANCE)
        .follower(Schematic.shooterTopRightMotorCanId, false)
        .follower(Schematic.shooterBottomRightMotorCanId, true)
        .follower(Schematic.shooterTopLeftMotorCanId, true)
        .simMoi(0.02);
  }

  private ShooterConstants() {}
}
