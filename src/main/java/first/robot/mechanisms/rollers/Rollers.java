package first.robot.mechanisms.rollers;

import first.robot.commands.CommandHelpers;
import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.rollers.RollersIO.RollersRequest;
import org.wpilib.command3.Command;

public class Rollers extends StateMechanism<RollersIOInputsAutoLogged, RollersRequest> {
  public Rollers(RollersIO io) {
    super("Rollers", io, new RollersIOInputsAutoLogged(), RollersRequest.STOP);
  }

  public void run() {
    write(RollersRequest.volts(RollersConstants.RUN_VOLTS));
  }

  public void reverse() {
    write(RollersRequest.volts(-RollersConstants.RUN_VOLTS));
  }

  public void stop() {
    write(RollersRequest.STOP);
  }

  public double getPosition() {
    return inputs.position;
  }

  public static class Commands {
    private final Rollers rollers;

    public Commands(Rollers rollers) {
      this.rollers = rollers;
    }

    public Command idle() {
      return rollers
          .run(
              coroutine -> {
                rollers.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Rollers.Idle");
    }

    public Command run() {
      return CommandHelpers.run(rollers, "Rollers.Run", rollers::run);
    }

    public Command reverse() {
      return CommandHelpers.run(rollers, "Rollers.Reverse", rollers::reverse);
    }

    public Command untilAtRequestedState() {
      return rollers.untilAtRequestedState();
    }

    public Command whenReady(Command hold, Command next) {
      return rollers.whenReady(hold, next);
    }
  }
}
