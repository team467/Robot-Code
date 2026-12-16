package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

@Logged
public abstract class FeedForwardFlywheel implements ControlledFlywheel, Mechanism {

  private final SimpleMotorFeedforward ff;
  private AngularVelocity setpoint;

  public FeedForwardFlywheel(double ks, double kv, double ka) {
    ff = new SimpleMotorFeedforward(ks, kv, ka);
  }

  @Override
  public boolean atSetpoint() {
    return getVelocity().equals(setpoint);
  }

  @Override
  public void stop() {
    setVoltage(Volts.zero());
  }

  @Override
  public void runAtVelocity(AngularVelocity setpoint) {
    this.setpoint = setpoint;

    setVoltage(
        Volts.of(ff.calculate(getVelocity().in(RadiansPerSecond), setpoint.in(RadiansPerSecond))));
  }

  public abstract void setVoltage(Voltage volts);

  public abstract AngularVelocity getVelocity();
}
