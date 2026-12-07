package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT;
import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_VOLTS;

import com.ctre.phoenix6.signals.InvertedValue;
import frc.lib.mechanisms.flywheels.KrakenFlywheel;
import frc.lib.mechanisms.flywheels.ReversibleFlywheel;
import frc.robot.Constants;
import frc.robot.Constants.RobotType;
import frc.robot.RobotState;
import frc.robot.Schematic;
import frc.robot.subsystems.intake.extend.IntakeExtend;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class Intake {

  private final ReversibleFlywheel rollers;
  private final IntakeExtend extend;

  public Intake(IntakeExtend extend) {
    this.rollers = new KrakenFlywheel("Intake Rollers", CANPort.CAN_D0, Schematic.intakeMotorCanId,
        InvertedValue.CounterClockwise_Positive, INTAKE_ROLLERS_MOTOR_CURRENT_LIMIT, INTAKE_VOLTS);
    this.extend = extend;

    if (Constants.getRobot() == RobotType.ROBOT_SIMBOT) {
    }
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Intake Machine");

    var idling = machine.addState(Command.noRequirements(coro -> {
      while (true) {
        rollers.stop();
        coro.yield();
      }
    }).named("Intake Idle"));
    var retracting = machine.addState(extend.retract());
    var intaking = machine.addState(Command.noRequirements(coro -> {
      coro.fork(extend.extend()); // Bring out the intake
      while (true) {
        rollers.run();
        coro.yield();
      }
    }).named("Intaking"));
    var outtaking = machine.addState(Command.noRequirements(coro -> {
      coro.awaitAny(extend.extend()); // Extend first
      while (true) {
        rollers.reverse();
        coro.yield();
      }
    }).named("Intake Outtaking"));

    idling.switchTo(retracting).when(() -> RobotState.intakeRetract);
    idling.switchTo(intaking).when(() -> RobotState.intake);
    idling.switchTo(outtaking).when(() -> RobotState.outtake);

    retracting.switchTo(idling)
        .when(() -> !RobotState.intake && !RobotState.outtake && !RobotState.intakeRetract);
    retracting.switchTo(intaking).when(() -> RobotState.intake);
    retracting.switchTo(outtaking).when(() -> RobotState.outtake);

    intaking.switchTo(idling)
        .when(() -> !RobotState.intake && !RobotState.outtake && !RobotState.intakeRetract);
    intaking.switchTo(retracting).when(() -> RobotState.intakeRetract);
    intaking.switchTo(outtaking).when(() -> RobotState.outtake);

    outtaking.switchTo(idling)
        .when(() -> !RobotState.intake && !RobotState.outtake && !RobotState.intakeRetract);
    outtaking.switchTo(retracting).when(() -> RobotState.intakeRetract);
    outtaking.switchTo(intaking).when(() -> RobotState.intake);

    machine.setInitialState(retracting);

    return machine;
  }
}
