package frc.lib.motors;

import static org.wpilib.units.Units.Volts;

import frc.lib.utils.TunableWatcher;
import java.util.function.Supplier;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Common stuff for every motor wrapper so subsystems dont care what controller they're on. All
 * positions/velocities are mechanism side (gear ratio already applied).
 */
public interface Motor {

  enum ControlMode {
    STOPPED,
    VOLTAGE,
    VELOCITY,
    POSITION
  }

  void setVoltage(Voltage volts);

  default void setVoltage(double volts) {
    setVoltage(Volts.of(volts));
  }

  /** Closed loop velocity on the motor controller. */
  void setVelocity(AngularVelocity velocity);

  /** Closed loop position on the motor controller. */
  void setPosition(Angle position);

  void stop();

  /** Tells the encoder it is now at this position. */
  void resetPosition(Angle position);

  Angle getPosition();

  AngularVelocity getVelocity();

  Voltage getAppliedVoltage();

  Current getCurrent();

  ControlMode getControlMode();

  /** Only true in velocity/position mode and within the tolerance from the config. */
  boolean atSetpoint();

  boolean isConnected();

  MotorConfig getConfig();

  /** Re-sends the config to the motor, call this after changing it (like from a tunable). */
  void applyConfig();

  /**
   * Whenever a tunable in {@code tunableClass} changes, rebuilds the config with {@code config} and
   * sends the tunable parts (gains, limits, inversion...) to the motor. IDs and followers stay put.
   */
  default void retuneOn(Class<?> tunableClass, Supplier<MotorConfig> config) {
    TunableWatcher.registerTunableWatcher(
        tunableClass,
        () -> {
          getConfig().copyTunables(config.get());
          applyConfig();
        });
  }
}
