package first.robot.mechanisms.intake.extend;

import static first.robot.mechanisms.intake.IntakeConstants.*;

import first.robot.mechanisms.framework.StateComponent;
import first.robot.mechanisms.intake.extend.IntakeExtendIO.ExtendIOOutputMode;
import first.robot.mechanisms.intake.extend.IntakeExtendIO.IntakeExtendRequest;

public class IntakeExtend
    extends StateComponent<IntakeExtendIOInputsAutoLogged, IntakeExtendRequest> {
  private final IntakeExtendIO io;

  public IntakeExtend(IntakeExtendIO io) {
    super("Intake/Extend", io, new IntakeExtendIOInputsAutoLogged(), IntakeExtendRequest.STOP);
    this.io = io;
  }

  public void setPosition(double position) {
    write(IntakeExtendRequest.position(position));
  }

  public void setVoltage(double volts) {
    write(IntakeExtendRequest.volts(volts));
  }

  public void stop() {
    write(IntakeExtendRequest.STOP);
  }

  public void resetPosition() {
    io.resetPosition();
  }

  @Override
  protected IntakeExtendRequest disabledRequest(IntakeExtendRequest current) {
    return current.mode() == ExtendIOOutputMode.VOLTAGE ? IntakeExtendRequest.STOP : current;
  }

  @Override
  public boolean atRequestedState() {
    return switch (requestedState().mode()) {
      case POSITION -> atPosition(requestedState().targetPosition());
      case VOLTAGE, STOP -> true;
    };
  }

  public boolean isInVoltageMode() {
    return requestedState().mode() == ExtendIOOutputMode.VOLTAGE;
  }

  public boolean isDeployed() {
    return Math.abs(inputs.position - EXTEND_POS) < Math.abs(inputs.position - COLLAPSE_POS);
  }

  public boolean atPosition(double position) {
    return atPosition(position, POSITION_TOLERANCE);
  }

  public boolean atPosition(double position, double tolerance) {
    return Math.abs(inputs.position - position) <= tolerance;
  }

  public boolean getLimitSwitchState() {
    return inputs.limitSwitchPressed;
  }
}
