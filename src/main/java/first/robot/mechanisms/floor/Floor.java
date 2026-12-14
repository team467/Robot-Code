package first.robot.mechanisms.floor;

import first.robot.commands.CommandHelpers;
import first.robot.mechanisms.floor.FloorIO.FloorRequest;
import first.robot.mechanisms.framework.StateMechanism;
import org.wpilib.command3.Command;

public class Floor extends StateMechanism<FloorIOInputsAutoLogged, FloorRequest> {
  public Floor(FloorIO io) {
    super("Floor", io, new FloorIOInputsAutoLogged(), FloorRequest.STOP);
  }

  public void run() {
    write(FloorRequest.volts(FloorConstants.RUN_VOLTS));
  }

  public void reverse() {
    write(FloorRequest.volts(-FloorConstants.RUN_VOLTS));
  }

  public void stop() {
    write(FloorRequest.STOP);
  }

  public double getPosition() {
    return inputs.position;
  }

  public static class Commands {
    private final Floor floor;

    public Commands(Floor floor) {
      this.floor = floor;
    }

    public Command idle() {
      return floor
          .run(
              coroutine -> {
                floor.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Floor.Idle");
    }

    public Command run() {
      return CommandHelpers.run(floor, "Floor.Run", floor::run);
    }

    public Command reverse() {
      return CommandHelpers.run(floor, "Floor.Reverse", floor::reverse);
    }

    public Command untilAtRequestedState() {
      return floor.untilAtRequestedState();
    }

    public Command whenReady(Command hold, Command next) {
      return floor.whenReady(hold, next);
    }
  }
}
