package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.FEED_VOLTS;

import frc.lib.SubsystemBase;
import frc.lib.motors.SparkMaxMotor;
import frc.robot.RobotState;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;

/** Feeds balls up from the magic carpet into the shooter. */
@Logged
public class Indexer extends SubsystemBase {

  private final SparkMaxMotor motor = new SparkMaxMotor(IndexerConstants.motor());

  public Indexer() {
    motor.retuneOn(IndexerConstants.class, IndexerConstants::motor);
  }

  public Command feed() {
    return runRepeatedly(() -> motor.setVoltage(FEED_VOLTS)).named("Indexer Feed");
  }

  public Command reverse() {
    return runRepeatedly(() -> motor.setVoltage(FEED_VOLTS.times(-1))).named("Indexer Reverse");
  }

  public Command stop() {
    return runRepeatedly(motor::stop).named("Indexer Stop");
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Indexer");

    var idle = machine.addState(stop());
    var feeding = machine.addState(feed());
    var reversing = machine.addState(reverse());

    idle.switchTo(reversing).when(RobotState::isOuttake);
    idle.switchTo(feeding).when(RobotState::isShooterIsShooting);

    feeding.switchTo(reversing).when(RobotState::isOuttake);
    feeding.switchTo(idle).when(() -> !RobotState.isShooterIsShooting());

    reversing
        .switchTo(feeding)
        .when(() -> !RobotState.isOuttake() && RobotState.isShooterIsShooting());
    reversing.switchTo(idle).when(() -> !RobotState.isOuttake());

    machine.setInitialState(idle);
    return machine;
  }
}
