package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT;
import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_VOLTS;

import com.ctre.phoenix6.signals.InvertedValue;
import frc.lib.SubsystemBase;
import frc.lib.mechanisms.flywheels.KrakenFlywheel;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.Schematic;
import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class Intake extends SubsystemBase {

  private final KrakenFlywheel rollers;
  private final IntakeExtend extend;

  public Intake() {
    this.rollers =
        new KrakenFlywheel(
            "Intake Rollers",
            CANPort.CAN_D0,
            Schematic.intakeMotorCanId,
            InvertedValue.CounterClockwise_Positive,
            INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT,
            INTAKE_VOLTS);
    this.extend = new IntakeExtend();

    if (Constants.getRobot() == RobotType.ROBOT_SIMBOT) {}
  }

  public Command stop() {
    return rollers.stop();
  }

  public Command retract() {
    return extend.retract();
  }

  public Command intake() {
    return run(
            coro -> {
              coro.await(extend.extend());
              coro.fork(rollers.run());
              while (true) {
                coro.yield();
              }
            })
        .named("Intake Run");
  }

  public Command outtake() {
    return run(
            coro -> {
              coro.await(extend.extend());
              coro.fork(rollers.reverse());
              while (true) {
                coro.yield();
              }
            })
        .named("Intake Outtake");
  }
}
