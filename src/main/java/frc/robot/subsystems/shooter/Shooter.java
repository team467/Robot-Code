package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.MAX_RPM;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import frc.lib.SubsystemBase;
import frc.lib.motors.Motor;
import frc.lib.motors.SparkMaxMotor;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/** 4 neo flywheel. */
@Logged
public class Shooter extends SubsystemBase {

  private final SparkMaxMotor flywheel = new SparkMaxMotor(ShooterConstants.motor());

  public Shooter() {
    flywheel.retuneOn(ShooterConstants.class, ShooterConstants::motor);
    setDefaultCommand(stop());
  }

  /** Shooter regression, distance to hub -> RPM. */
  public static AngularVelocity calculateSetpoint(Distance distance) {
    double meters = distance.in(Meters);
    AngularVelocity velocity = RPM.of(25.30184 * meters * meters - 47.12642 * meters + 1001.70713);
    return velocity.gt(MAX_RPM) ? MAX_RPM : velocity;
  }

  @Logged(name = "Spinning")
  public boolean isSpinning() {
    return flywheel.getControlMode() == Motor.ControlMode.VELOCITY;
  }

  @Logged(name = "At Speed")
  public boolean atSpeed() {
    return isSpinning() && flywheel.atSetpoint();
  }

  public Command stop() {
    return runRepeatedly(flywheel::stop).named("Shooter Idle");
  }

  /**
   * Spins up and holds speed until canceled. The setpoint is grabbed once at the start so it doesnt
   * jump around while we aim.
   */
  public Command spinUp(Supplier<AngularVelocity> setpoint) {
    return run(
            coro -> {
              AngularVelocity target = setpoint.get();
              while (true) {
                flywheel.setVelocity(target);
                coro.yield();
              }
            })
        .named("Shooter Spin Up");
  }
}
