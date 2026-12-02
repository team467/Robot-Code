package first.robot.mechanisms.Intake.Extend;

import static first.robot.constants.IntakeConstants.*;

import first.robot.mechanisms.Intake.Extend.IntakeExtendIO.ExtendIOOutputMode;
import first.robot.mechanisms.Intake.Extend.IntakeExtendIO.IntakeExtendIOOutputs;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;

public class IntakeExtend {
  private record StateRequest(ExtendIOOutputMode mode, double targetPosition, double targetVolts) {}

  private final IntakeExtendIO io;
  private final IntakeExtendIOInputsAutoLogged inputs = new IntakeExtendIOInputsAutoLogged();
  private final IntakeExtendIOOutputs outputs = new IntakeExtendIOOutputs();

  private StateRequest requestedState = new StateRequest(ExtendIOOutputMode.STOP, 0.0, 0.0);

  public IntakeExtend(IntakeExtendIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void write(StateRequest request) {
    requestedState = request;
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakeExtend", inputs);
  }

  public void applyOutputs() {
    outputs.mode = requestedState.mode();
    outputs.targetPosition = requestedState.targetPosition();
    outputs.targetVolts = requestedState.targetVolts();
    io.applyOutputs(outputs);
  }

  // Actions

  public void setPosition(double position) {
    write(new StateRequest(ExtendIOOutputMode.POSITION, position, 0.0));
  }

  public void setVoltage(double volts) {
    write(new StateRequest(ExtendIOOutputMode.VOLTAGE, 0.0, volts));
  }

  public void stop() {
    write(new StateRequest(ExtendIOOutputMode.STOP, 0.0, 0.0));
  }

  /** Zeroes the encoder. A one-time sensor reset, not a requested state. */
  public void resetPosition() {
    io.resetPosition();
  }

  // State

  public boolean isInVoltageMode() {
    return requestedState.mode() == ExtendIOOutputMode.VOLTAGE;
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
