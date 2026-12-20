package frc.robot.subsystems.shooter;

import static frc.robot.Schematic.shooterBottomLeftMotorCanId;
import static frc.robot.Schematic.shooterBottomRightMotorCanId;
import static frc.robot.Schematic.shooterTopLeftMotorCanId;
import static frc.robot.Schematic.shooterTopRightMotorCanId;
import static frc.robot.subsystems.shooter.ShooterConstants.CURRENT_LIMIT;
import static frc.robot.subsystems.shooter.ShooterConstants.GEAR_RATIO;
import static frc.robot.subsystems.shooter.ShooterConstants.IDLE_MODE;
import static frc.robot.subsystems.shooter.ShooterConstants.KA;
import static frc.robot.subsystems.shooter.ShooterConstants.KS;
import static frc.robot.subsystems.shooter.ShooterConstants.KV;
import static frc.robot.subsystems.shooter.ShooterConstants.VOLTAGE_COMPENSATION;
import static org.wpilib.hardware.bus.CANPort.CAN_D0;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.lib.SubsystemBase;
import frc.lib.mechanisms.flywheels.SparkFlywheelSim;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

@Logged
public class Shooter extends SubsystemBase {

  private final SparkMax topLeftMotor;
  private final SparkMax topRightMotor;
  private final SparkMax bottomLeftMotor;
  private final SparkMax bottomRightMotor;
  private final SparkClosedLoopController controller;

  public Shooter() {
    super();

    topLeftMotor = new SparkMax(CAN_D0, shooterTopLeftMotorCanId, MotorType.kBrushless);
    topRightMotor = new SparkMax(CAN_D0, shooterTopRightMotorCanId, MotorType.kBrushless);
    bottomLeftMotor = new SparkMax(CAN_D0, shooterBottomLeftMotorCanId, MotorType.kBrushless);
    bottomRightMotor = new SparkMax(CAN_D0, shooterBottomRightMotorCanId, MotorType.kBrushless);

    var bottomLeftMotorConfig = new SparkMaxConfig();
    bottomLeftMotorConfig
        .inverted(false)
        .idleMode(IDLE_MODE)
        .voltageCompensation(VOLTAGE_COMPENSATION)
        .smartCurrentLimit(CURRENT_LIMIT)
        .secondaryCurrentLimit(CURRENT_LIMIT);
    bottomLeftMotorConfig.closedLoop.feedForward.kS(KS).kA(KA).kV(KV);

    bottomLeftMotor.configure(
        bottomLeftMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    controller = bottomLeftMotor.getClosedLoopController();

    topRightMotor.configure(
        new SparkMaxConfig().follow(bottomLeftMotor),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    bottomRightMotor.configure(
        new SparkMaxConfig().follow(bottomLeftMotor, true),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    topLeftMotor.configure(
        new SparkMaxConfig().follow(bottomLeftMotor, true),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    if (Constants.getRobot() == RobotType.ROBOT_SIMBOT) {
      new SparkFlywheelSim(bottomLeftMotor, 0.02, GEAR_RATIO, 4);
    }
  }

  /**
   * Calculates a setpoint (in radians per second) based on distance
   *
   * @param distance Distance
   * @return Setpoint in radians per second
   */
  public static AngularVelocity calculateSetpoint(Distance distance) {
    // calculate rpm depending on distance
    AngularVelocity velocity =
        RPM.of(
            25.30184 * Math.pow(distance.in(Meters), 2)
                - 47.12642 * distance.in(Meters)
                + 1001.70713);
    if (velocity.gt(RPM.of(1550))) {
      return RPM.of(1550);
    } else {
      return velocity;
    }
  }

  public Command stop() {
    return run(
            coro -> {
              while (true) {
                controller.setSetpoint(0, ControlType.kVoltage);
                coro.yield();
              }
            })
        .named("Shooter Idle");
  }

  public Command shootAtVelocity(AngularVelocity setpoint) {
    return run(
            coro -> {
              controller.setSetpoint(setpoint.in(RPM), ControlType.kVelocity);
              while (controller.isAtSetpoint().get(false)) {
                coro.yield();
              }
            })
        .named("Shooter Shoot");
  }
}
