package first.robot.mechanisms.Intake;

import first.robot.mechanisms.Intake.Extend.IntakeExtend;
import first.robot.mechanisms.Intake.Extend.IntakeExtendIO;
import first.robot.mechanisms.Intake.Rollers.IntakeRoller;
import first.robot.mechanisms.Intake.Rollers.IntakeRollerIO;
import org.wpilib.command3.Mechanism;

/**
 * The intake as one mechanism: an extension arm and a set of rollers. Each half keeps its own
 * requested state; the actions here forward to them.
 */
public class Intake implements Mechanism {
  private final IntakeExtend extend;
  private final IntakeRoller roller;

  public Intake(IntakeExtendIO extendIO, IntakeRollerIO rollerIO) {
    extend = new IntakeExtend(extendIO);
    roller = new IntakeRoller(rollerIO);
  }

  /** Write half of the cycle. Executes the most recently requested state of both halves. */
  public void applyOutputs() {
    extend.applyOutputs();
    roller.applyOutputs();
  }

  // Extend actions

  public void setExtendPosition(double position) {
    extend.setPosition(position);
  }

  public void setExtendVolts(double volts) {
    extend.setVoltage(volts);
  }

  public void stopExtend() {
    extend.stop();
  }

  public void resetExtendPosition() {
    extend.resetPosition();
  }

  // Roller actions

  public void runRollers() {
    roller.intake();
  }

  public void outtakeRollers() {
    roller.outtake();
  }

  public void stopRollers() {
    roller.stop();
  }

  // State

  public boolean isDeployed() {
    return extend.isDeployed();
  }

  public boolean isIntaking() {
    return roller.isIntaking();
  }

  public boolean isExtendInVoltageMode() {
    return extend.isInVoltageMode();
  }

  public boolean atPosition(double position) {
    return extend.atPosition(position);
  }

  public boolean atPosition(double position, double tolerance) {
    return extend.atPosition(position, tolerance);
  }

  public boolean getLimitSwitchState() {
    return extend.getLimitSwitchState();
  }
}
