package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Volts;

import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.controller.PIDController;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Voltage;

@Logged
public class PIDFlywheel implements ControlledFlywheel, Mechanism {

  private final PIDController pid;
  private final Consumer<Voltage> setVoltage;
  private final Supplier<AngularVelocity> getVelocity;
  private AngularVelocity setpoint;

  public PIDFlywheel(
      double kp,
      double kd,
      double ki,
      Consumer<Voltage> setVoltage,
      Supplier<AngularVelocity> getVelocity) {
    pid = new PIDController(kp, ki, kd);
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
    setVoltage.accept(Volts.of(pid.calculate(getVelocity.get().in(RPM), setpoint.in(RPM))));
  }
}
