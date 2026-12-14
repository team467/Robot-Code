package first.robot.mechanisms.shooter;

import first.robot.commands.CommandHelpers;
import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.shooter.ShooterIO.ShooterRequest;
import org.wpilib.command3.Command;

public class Shooter extends StateMechanism<ShooterIOInputsAutoLogged, ShooterRequest> {
  public Shooter(ShooterIO io) {
    super("Shooter", io, new ShooterIOInputsAutoLogged(), ShooterRequest.STOP);
  }

  public void run() {
    write(ShooterRequest.volts(ShooterConstants.RUN_VOLTS));
  }

  public void reverse() {
    write(ShooterRequest.volts(-ShooterConstants.RUN_VOLTS));
  }

  public void setVelocity(double velocity) {
    write(ShooterRequest.velocity(velocity));
  }

  public void spin() {
    setVelocity(ShooterConstants.TARGET_VELOCITY);
  }

  public void stop() {
    write(ShooterRequest.STOP);
  }

  public double getPosition() {
    return inputs.position;
  }

  public double getVelocity() {
    return inputs.velocity;
  }

  @Override
  public boolean atRequestedState() {
    return switch (requestedState().mode()) {
      case VELOCITY ->
          Math.abs(inputs.velocity - requestedState().targetVelocity())
              <= ShooterConstants.VELOCITY_TOLERANCE;
      case VOLTAGE, STOP -> true;
    };
  }

  public static class Commands {
    private final Shooter shooter;

    public Commands(Shooter shooter) {
      this.shooter = shooter;
    }

    public Command idle() {
      return shooter
          .run(
              coroutine -> {
                shooter.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Shooter.Idle");
    }

    public Command spinVelocity(double targetVelocity) {
      return CommandHelpers.run(
          shooter, "Shooter.VelocityShoot", () -> shooter.setVelocity(targetVelocity));
    }

    public Command spinDistance(double targetDistance) {
      double targetVelocity =
          ShooterConstants.SHOT_CURVE_A * Math.pow(targetDistance, 2)
              + ShooterConstants.SHOT_CURVE_B * targetDistance
              + ShooterConstants.SHOT_CURVE_C;
      return spinVelocity(targetVelocity);
    }

    public Command untilAtRequestedState() {
      return shooter.untilAtRequestedState();
    }

    public Command whenReady(Command hold, Command next) {
      return shooter.whenReady(hold, next);
    }
  }
}
