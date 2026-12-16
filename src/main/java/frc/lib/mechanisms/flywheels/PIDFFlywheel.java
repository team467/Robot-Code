package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

@Logged
public class PIDFFlywheel implements ControlledFlywheel, Mechanism {

  private final PIDController pid;
  private final SimpleMotorFeedforward ff;
  private final Consumer<Voltage> setVoltage;
  private final Supplier<AngularVelocity> getVelocity;
  private AngularVelocity setpoint;

  public PIDFFlywheel(
      double kp,
      double kd,
      double ki,
      double ks,
      double kv,
      double ka,
      Consumer<Voltage> setVoltage,
      Supplier<AngularVelocity> getVelocity) {
    pid = new PIDController(kp, ki, kd);
    ff = new SimpleMotorFeedforward(ks, kv, ka);
    this.setVoltage = setVoltage;
    this.getVelocity = getVelocity;
  }

  @Override
  public boolean atSetpoint() {
    return setpoint != null && getVelocity.get().equals(setpoint);
  }

  @Override
  public void stop() {
    setpoint = null;
    pid.reset();
    setVoltage.accept(Volts.zero());
  }

  @Override
  public void runAtVelocity(AngularVelocity setpoint) {
    this.setpoint = setpoint;
    AngularVelocity velocity = getVelocity.get();
    double pidVolts = pid.calculate(velocity.in(RPM), setpoint.in(RPM));
    double ffVolts = ff.calculate(velocity.in(RadiansPerSecond), setpoint.in(RadiansPerSecond));
    setVoltage.accept(Volts.of(pidVolts + ffVolts));
  }
}
