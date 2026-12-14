package first.robot.mechanisms.intake;

import first.robot.commands.CommandHelpers;
import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.intake.IntakeIO.IntakeRequest;
import org.wpilib.command3.Command;

public class Intake extends StateMechanism<IntakeIOInputsAutoLogged, IntakeRequest> {
  public Intake(IntakeIO io) {
    super("Intake", io, new IntakeIOInputsAutoLogged(), IntakeRequest.STOP);
  }

  public void run() {
    write(IntakeRequest.volts(IntakeConstants.RUN_VOLTS));
  }

  public void reverse() {
    write(IntakeRequest.volts(-IntakeConstants.RUN_VOLTS));
  }

  public void setPosition(double position) {
    write(IntakeRequest.position(position));
  }

  public void stop() {
    write(IntakeRequest.STOP);
  }

  public double getPosition() {
    return inputs.position;
  }

  public boolean limitSwich() {
    return inputs.limitSwich;
  }

  @Override
  public boolean atRequestedState() {
    return switch (requestedState().mode()) {
      case POSITION ->
          Math.abs(inputs.position - requestedState().targetPosition())
              <= IntakeConstants.POSITION_TOLERANCE;
      case VOLTAGE, STOP -> true;
    };
  }

  public static class Commands {
    private final Intake intake;

    public Commands(Intake intake) {
      this.intake = intake;
    }

    public Command idle() {
      return intake
          .run(
              coroutine -> {
                intake.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Intake.Idle");
    }

    public Command extend() {
      return CommandHelpers.goTo(
          intake, "Intake.Extend", () -> intake.setPosition(IntakeConstants.extendPos));
    }

    public Command collapse() {
      return intake
          .run(
              coroutine -> {
                intake.run();
                coroutine.waitUntil(() -> intake.limitSwich());
                intake.stop();
                coroutine.yield();
              })
          .named("Intake.Collapse");
    }

    public Command untilAtRequestedState() {
      return intake.untilAtRequestedState();
    }

    public Command whenReady(Command hold, Command next) {
      return intake.whenReady(hold, next);
    }
  }
}
