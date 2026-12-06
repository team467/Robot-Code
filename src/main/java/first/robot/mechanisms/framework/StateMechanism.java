package first.robot.mechanisms.framework;

import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Mechanism;

public abstract class StateMechanism<I extends LoggableInputs, R extends Record>
    extends StateComponent<I, R> implements Mechanism {
  protected StateMechanism(String logKey, StateIO<? super I, R> io, I inputs, R initialRequest) {
    super(logKey, io, inputs, initialRequest);
    ownedBy(this);
  }
}
