package first.robot.example;

import first.robot.commands.CommandHelpers;
import first.robot.example.ExampleIO.ExampleRequest;
import first.robot.mechanisms.framework.StateMechanism;
import org.wpilib.command3.Command;

public class Example extends StateMechanism<ExampleIOInputsAutoLogged, ExampleRequest> {
  public Example(ExampleIO io) {
    super("Example", io, new ExampleIOInputsAutoLogged(), ExampleRequest.STOP);
  }

  public void run() {
    write(ExampleRequest.volts(ExampleConstants.RUN_VOLTS));
  }

  public void reverse() {
    write(ExampleRequest.volts(-ExampleConstants.RUN_VOLTS));
  }

  public void setPosition(double position) {
    write(ExampleRequest.position(position));
  }

  public void stop() {
    write(ExampleRequest.STOP);
  }

  public double getPosition() {
    return inputs.position;
  }

  @Override
  public boolean atRequestedState() {
    return switch (requestedState().mode()) {
      case POSITION ->
          Math.abs(inputs.position - requestedState().targetPosition())
              <= ExampleConstants.POSITION_TOLERANCE;
      case VOLTAGE, STOP -> true;
    };
  }

  public static class Commands {
    private final Example example;

    public Commands(Example example) {
      this.example = example;
    }

    public Command idle() {
      return example
          .run(
              coroutine -> {
                example.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Example.Idle");
    }

    public Command run() {
      return CommandHelpers.run(example, "Example.Run", example::run);
    }

    public Command reverse() {
      return CommandHelpers.run(example, "Example.Reverse", example::reverse);
    }

    public Command untilAtRequestedState() {
      return example.untilAtRequestedState();
    }

    public Command whenReady(Command hold, Command next) {
      return example.whenReady(hold, next);
    }
  }
}
