package first.robot.mechanisms.shooter;

import static first.robot.commands.CommandHelpers.*;
import static org.wpilib.units.Units.RPM;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

public class ShooterCommands {
  private final Shooter shooter;

  public ShooterCommands(Shooter shooter) {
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

  public Command stop() {
    return shooter.run(coroutine -> shooter.stop()).named("Shooter.Stop");
  }

  public Command setVoltage(DoubleSupplier volts) {
    return hold(shooter, "Shooter.SetVoltage", () -> shooter.setVoltage(volts.getAsDouble()));
  }

  public Command setVelocity(Supplier<AngularVelocity> velocity) {
    return hold(shooter, "Shooter.SetVelocity", () -> shooter.setTargetVelocity(velocity.get()));
  }

  public Command spinUp(double velocityRpm) {
    return setVelocity(() -> RPM.of(velocityRpm));
  }

  public Command spinUpHub() {
    return setVelocity(() -> ShooterConstants.CLOSE_HUB_SHOOTER_RPM);
  }

  public Command spinUpForDistance(Supplier<Distance> targetDistance) {
    return setVelocity(shooter.calculateSetpoint(targetDistance));
  }
}
