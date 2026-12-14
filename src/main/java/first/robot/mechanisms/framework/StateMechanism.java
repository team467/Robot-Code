package first.robot.mechanisms.framework;

import org.littletonrobotics.junction.inputs.LoggableInputs;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public abstract class StateMechanism<I extends LoggableInputs, R extends Record>
    extends StateComponent<I, R> implements Mechanism {
  private final String name;

  protected StateMechanism(String logKey, StateIO<? super I, R> io, I inputs, R initialRequest) {
    super(logKey, io, inputs, initialRequest);
    this.name = logKey;
    ownedBy(this);
  }

  public Command untilAtRequestedState() {
    return Command.noRequirements(coroutine -> coroutine.waitUntil(this::atRequestedState))
        .named(name + ".UntilAtRequestedState");
  }

  public Command whenReady(Command hold, Command next) {
    return Command.noRequirements(
            coroutine -> {
              coroutine.fork(hold);
              coroutine.yield();
              coroutine.waitUntil(this::atRequestedState);
              coroutine.await(next);
            })
        .named(hold.name() + " then " + next.name());
  }
}
