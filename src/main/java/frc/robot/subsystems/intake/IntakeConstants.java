package frc.robot.subsystems.intake;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import frc.lib.motors.MotorConfig;
import frc.lib.utils.Tunable;
import frc.robot.Schematic;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

@Tunable
public final class IntakeConstants {

  // rollers (kraken)
  public static Voltage INTAKE_VOLTS = Volts.of(8);
  public static Current ROLLERS_CURRENT_LIMIT = Amps.of(45);

  // extend (neo)
  // TODO: check wiring. on systemcore leds + digital inputs share smartio ports so this cant be 0
  // anymore (leds are on 0)
  public static int EXTEND_LIMIT_ID = 1;
  public static Current EXTEND_CURRENT_LIMIT = Amps.of(30);
  public static double EXTEND_KP = 0.046;
  public static double EXTEND_KI = 0.000004;
  public static double EXTEND_KD = 0.00001;
  public static Angle EXTEND_POS = Rotations.of(-13);
  public static Angle EXTEND_TOLERANCE = Rotations.of(0.5);

  /** Volts to drive the extend in with while homing on the limit switch. */
  public static Voltage HOME_VOLTS = Volts.of(3);

  static MotorConfig rollers() {
    return new MotorConfig("Rollers", Schematic.intakeMotorCanId)
        .currentLimit(ROLLERS_CURRENT_LIMIT);
  }

  static MotorConfig extend() {
    return new MotorConfig("Extend", Schematic.intakeExtendCanId)
        .currentLimit(EXTEND_CURRENT_LIMIT)
        .pid(EXTEND_KP, EXTEND_KI, EXTEND_KD)
        .positionTolerance(EXTEND_TOLERANCE)
        .simMoi(0.01);
  }

  private IntakeConstants() {}
}
