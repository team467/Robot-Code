package first.robot.mechanisms.intake;

import first.robot.mechanisms.framework.RequestedState;
import first.robot.mechanisms.intake.extend.IntakeExtend;
import first.robot.mechanisms.intake.extend.IntakeExtendIO;
import first.robot.mechanisms.intake.rollers.IntakeRoller;
import first.robot.mechanisms.intake.rollers.IntakeRollerIO;
import org.wpilib.command3.Mechanism;

public class Intake implements Mechanism, RequestedState {
  private final IntakeExtend extend;
  private final IntakeRoller roller;

  public Intake(IntakeExtendIO extendIO, IntakeRollerIO rollerIO) {
    extend = new IntakeExtend(extendIO);
    roller = new IntakeRoller(rollerIO);
    extend.ownedBy(this);
    roller.ownedBy(this);
  }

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

  public void runRollers() {
    roller.intake();
  }

  public void outtakeRollers() {
    roller.outtake();
  }

  public void stopRollers() {
    roller.stop();
  }

  @Override
  public boolean atRequestedState() {
    return extend.atRequestedState();
  }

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
