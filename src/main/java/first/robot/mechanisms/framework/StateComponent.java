package first.robot.mechanisms.framework;

import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;

public abstract class StateComponent<I extends LoggableInputs, R extends Record>
    implements RequestedState {
  private static final List<StateComponent<?, ?>> components = new ArrayList<>();

  protected final I inputs;
  private final String logKey;
  private final StateIO<? super I, R> io;
  private R requestedState;
  private R loggedState;
  private final R stopRequest;
  private Mechanism owner;

  protected StateComponent(String logKey, StateIO<? super I, R> io, I inputs, R initialRequest) {
    this.logKey = logKey;
    this.io = io;
    this.inputs = inputs;
    this.requestedState = initialRequest;
    this.stopRequest = initialRequest;
    components.add(this);
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs(logKey, inputs);
    periodic();
  }

  protected void periodic() {}

  public final void ownedBy(Mechanism owner) {
    this.owner = owner;
  }

  protected final void write(R request) {
    Ownership.check(owner);
    requestedState = request;
  }

  protected final R requestedState() {
    return requestedState;
  }

  protected R disabledRequest(R current) {
    return stopRequest;
  }

  public final void applyOutputs() {
    if (RobotState.isDisabled()) {
      requestedState = disabledRequest(requestedState);
    }
    if (!requestedState.equals(loggedState)) {
      Logger.recordOutput(logKey + "/Request", requestedState);
      loggedState = requestedState;
    }
    io.applyOutputs(requestedState);
  }

  @Override
  public boolean atRequestedState() {
    return true;
  }

  public static void applyAllOutputs() {
    for (StateComponent<?, ?> component : components) {
      component.applyOutputs();
    }
  }
}
