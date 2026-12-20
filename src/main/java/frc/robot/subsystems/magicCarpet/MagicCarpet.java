package frc.robot.subsystems.magicCarpet;

import static frc.robot.subsystems.magicCarpet.MagicCarpetConstants.BELT_VOLTS;

import frc.lib.SubsystemBase;
import frc.lib.motors.SparkMaxMotor;
import frc.robot.RobotState;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;

/** The belt on the floor of the hopper. */
@Logged
public class MagicCarpet extends SubsystemBase {

  private final SparkMaxMotor motor = new SparkMaxMotor(MagicCarpetConstants.motor());

  public MagicCarpet() {
    motor.retuneOn(MagicCarpetConstants.class, MagicCarpetConstants::motor);
  }

  public Command feed() {
    return runRepeatedly(() -> motor.setVoltage(BELT_VOLTS)).named("Magic Carpet Run");
  }

  public Command reverse() {
    return runRepeatedly(() -> motor.setVoltage(BELT_VOLTS.times(-1)))
        .named("Magic Carpet Reverse");
  }

  public Command stop() {
    return runRepeatedly(motor::stop).named("Magic Carpet Stop");
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Magic Carpet");

    var idle = machine.addState(stop());
    var running = machine.addState(feed());
    var reversing = machine.addState(reverse());

    idle.switchTo(reversing).when(RobotState::isOuttake);
    idle.switchTo(running).when(MagicCarpet::shouldRun);

    running.switchTo(reversing).when(RobotState::isOuttake);
    running.switchTo(idle).when(() -> !shouldRun());

    reversing.switchTo(running).when(() -> !RobotState.isOuttake() && shouldRun());
    reversing.switchTo(idle).when(() -> !RobotState.isOuttake());

    machine.setInitialState(idle);
    return machine;
  }

  private static boolean shouldRun() {
    return RobotState.isIntake() || RobotState.isShooterIsShooting();
  }
}
