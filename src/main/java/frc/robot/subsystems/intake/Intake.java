package frc.robot.subsystems.intake;

import static frc.robot.subsystems.intake.IntakeConstants.EXTEND_POS;
import static frc.robot.subsystems.intake.IntakeConstants.HOME_VOLTS;
import static frc.robot.subsystems.intake.IntakeConstants.INTAKE_VOLTS;
import static org.wpilib.units.Units.Rotations;

import frc.lib.SubsystemBase;
import frc.lib.motors.Motor;
import frc.lib.motors.SparkMaxMotor;
import frc.lib.motors.TalonFXMotor;
import frc.robot.RobotState;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.discrete.DigitalInput;

/** Over the bumper intake, kraken rollers on a neo extend arm. */
@Logged
public class Intake extends SubsystemBase {

  private final TalonFXMotor rollers = new TalonFXMotor(IntakeConstants.rollers());
  private final SparkMaxMotor extend = new SparkMaxMotor(IntakeConstants.extend());
  private final DigitalInput limitSwitch = new DigitalInput(IntakeConstants.EXTEND_LIMIT_ID);

  public Intake() {
    rollers.retuneOn(IntakeConstants.class, IntakeConstants::rollers);
    extend.retuneOn(IntakeConstants.class, IntakeConstants::extend);
  }

  @Logged(name = "Retracted")
  public boolean isRetracted() {
    if (RobotBase.isSimulation()) {
      // no limit switch in sim, just call it home near zero
      return extend.getPosition().in(Rotations) >= -0.1;
    }
    return limitSwitch.get();
  }

  @Logged(name = "Extended")
  public boolean isExtended() {
    return extend.getControlMode() == Motor.ControlMode.POSITION && extend.atSetpoint();
  }

  /** Drives in until the limit switch, zeroes, then holds still. */
  public Command retract() {
    return run(
            coro -> {
              rollers.stop();
              while (!isRetracted()) {
                extend.setVoltage(HOME_VOLTS);
                coro.yield();
              }
              extend.stop();
              extend.resetPosition(Rotations.zero());
              coro.park();
            })
        .named("Intake Retract");
  }

  public Command idle() {
    return runRepeatedly(
            () -> {
              rollers.stop();
              extend.stop();
            })
        .named("Intake Idle");
  }

  public Command intake() {
    return runRepeatedly(
            () -> {
              extend.setPosition(EXTEND_POS);
              rollers.setVoltage(INTAKE_VOLTS);
            })
        .named("Intake Intaking");
  }

  /** Gets the arm out first so we dont spit balls into the bumper. */
  public Command outtake() {
    return runRepeatedly(
            () -> {
              extend.setPosition(EXTEND_POS);
              if (isExtended()) {
                rollers.setVoltage(INTAKE_VOLTS.times(-1));
              } else {
                rollers.stop();
              }
            })
        .named("Intake Outtaking");
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Intake");

    var idling = machine.addState(idle());
    var retracting = machine.addState(retract());
    var intaking = machine.addState(intake());
    var outtaking = machine.addState(outtake());

    idling.switchTo(retracting).when(RobotState::isIntakeRetract);
    idling.switchTo(intaking).when(RobotState::isIntake);
    idling.switchTo(outtaking).when(RobotState::isOuttake);

    retracting.switchTo(intaking).when(RobotState::isIntake);
    retracting.switchTo(outtaking).when(RobotState::isOuttake);

    intaking.switchTo(outtaking).when(RobotState::isOuttake);
    intaking.switchTo(retracting).when(RobotState::isIntakeRetract);
    intaking.switchTo(idling).when(() -> !RobotState.isIntake());

    outtaking.switchTo(intaking).when(() -> !RobotState.isOuttake() && RobotState.isIntake());
    outtaking.switchTo(retracting).when(RobotState::isIntakeRetract);
    outtaking.switchTo(idling).when(() -> !RobotState.isOuttake());

    machine.setInitialState(retracting);
    return machine;
  }
}
