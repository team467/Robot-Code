package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT;
import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_VOLTS;

import com.ctre.phoenix6.signals.InvertedValue;
import frc.lib.SubsystemBase;
import frc.lib.mechanisms.flywheels.KrakenFlywheel;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.RobotState;
import frc.robot.Schematic;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class Intake extends SubsystemBase {

  private final KrakenFlywheel rollers;
  private final IntakeExtend extend;

  public Intake(IntakeExtend extend) {
    this.rollers =
        new KrakenFlywheel(
            "Intake Rollers",
            CANPort.CAN_D0,
            Schematic.intakeMotorCanId,
            InvertedValue.CounterClockwise_Positive,
            INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT,
            INTAKE_VOLTS);
    this.extend = extend;

    if (Constants.getRobot() == RobotType.ROBOT_SIMBOT) {
    }
  }

  public Command stop() {
    return rollers.stop();
  }

  public Command retract() {
    return extend.retract();
  }

  public Command intake() {
    return run(coro -> {
      coro.await(extend.extend());
      coro.fork(rollers.run());
      while (true) {
        coro.yield();
      }
    }).named("Intake Run");
  }

  public Command outtake() {
    return run(coro -> {
      coro.await(extend.extend());
      coro.fork(rollers.reverse());
      while (true) {
        coro.yield();
      }
    }).named("Intake Outtake");
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Intake Machine");

    var idling =
        machine.addState(
            Command.noRequirements(
                    coro -> {
                      while (true) {
                        rollers.stop();
                        coro.yield();
                      }
                    })
                .named("Intake Idle"));
    var retracting = machine.addState(extend.retract());
    var intaking =
        machine.addState(
            Command.noRequirements(
                    coro -> {
                      coro.fork(extend.extend()); // Bring out the intake
                      while (true) {
                        rollers.run();
                        coro.yield();
                      }
                    })
                .named("Intaking"));
    var outtaking =
        machine.addState(
            Command.noRequirements(
                    coro -> {
                      coro.awaitAny(extend.extend()); // Extend first
                      while (true) {
                        rollers.reverse();
                        coro.yield();
                      }
                    })
                .named("Intake Outtaking"));

    idling.switchTo(retracting).when(RobotState::isIntakeRetract);
    idling.switchTo(intaking).when(RobotState::isIntake);
    idling.switchTo(outtaking).when(RobotState::isOuttake);

    retracting
        .switchTo(idling)
        .when(() ->
            !RobotState.isIntake() && !RobotState.isOuttake() && !RobotState.isIntakeRetract());
    retracting.switchTo(intaking).when(RobotState::isIntake);
    retracting.switchTo(outtaking).when(RobotState::isOuttake);

    intaking
        .switchTo(idling)
        .when(() ->
            !RobotState.isIntake() && !RobotState.isOuttake() && !RobotState.isIntakeRetract());
    intaking.switchTo(retracting).when(RobotState::isIntakeRetract);
    intaking.switchTo(outtaking).when(RobotState::isOuttake);

    outtaking
        .switchTo(idling)
        .when(() ->
            !RobotState.isIntake() && !RobotState.isOuttake() && !RobotState.isIntakeRetract());
    outtaking.switchTo(retracting).when(RobotState::isIntakeRetract);
    outtaking.switchTo(intaking).when(RobotState::isIntake);

    machine.setInitialState(retracting);

    return machine;
  }
}
