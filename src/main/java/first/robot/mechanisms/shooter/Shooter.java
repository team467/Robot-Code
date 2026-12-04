package first.robot.mechanisms.shooter;

import static first.robot.Constants.LOOP_PERIOD_SECONDS;
import static first.robot.mechanisms.shooter.ShooterConstants.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.shooter.ShooterIO.ShooterIOOutputMode;
import first.robot.mechanisms.shooter.ShooterIO.ShooterRequest;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert;

public class Shooter extends StateMechanism<ShooterIOInputsAutoLogged, ShooterRequest> {
  private final LinearFilter accelFilter = LinearFilter.movingAverage(5);
  private double lastWheelVelocity = 0.0;
  private int settledLoops = 0;
  private double settleReferenceTarget = 0.0;

  private final Alert disconnectedAlert =
      new Alert("shooter-disconnected", "A shooter motor is not responding", Alert.Level.HIGH);

  public Shooter(ShooterIO io) {
    super("Shooter", io, new ShooterIOInputsAutoLogged(), ShooterRequest.STOP);
  }

  @Override
  protected void periodic() {
    disconnectedAlert.set(!inputs.connected);

    updateSettleDetection();

    Logger.recordOutput("Shooter/WheelRPM", toRpm(inputs.shooterWheelVelocityRadPerSec));
    Logger.recordOutput("Shooter/SetpointRPM", toRpm(setpointRadPerSec()));
  }

  private void updateSettleDetection() {
    double wheelAccel =
        accelFilter.calculate(
            (inputs.shooterWheelVelocityRadPerSec - lastWheelVelocity) / LOOP_PERIOD_SECONDS);
    lastWheelVelocity = inputs.shooterWheelVelocityRadPerSec;

    double target = setpointRadPerSec();
    boolean targetMoved = Math.abs(target - settleReferenceTarget) > toleranceRadPerSec();
    if (Math.abs(wheelAccel) > SETTLED_ACCEL || targetMoved) {
      settledLoops = 0;
      settleReferenceTarget = target;
    } else {
      settledLoops++;
    }
    Logger.recordOutput("Shooter/WheelAccelRadPerSec2", wheelAccel);
  }

  public void setTargetVelocity(AngularVelocity velocity) {
    write(ShooterRequest.velocity(velocity.in(RadiansPerSecond)));
  }

  public void setVoltage(double volts) {
    write(ShooterRequest.volts(volts));
  }

  public void stop() {
    write(ShooterRequest.STOP);
  }

  public AngularVelocity getSetpoint() {
    return RadiansPerSecond.of(setpointRadPerSec());
  }

  private double setpointRadPerSec() {
    return requestedState().mode() == ShooterIOOutputMode.VELOCITY
        ? requestedState().targetVelocityRadPerSec()
        : 0.0;
  }

  @Override
  @AutoLogOutput(key = "Shooter/AtRequestedState")
  public boolean atRequestedState() {
    return switch (requestedState().mode()) {
      case VELOCITY ->
          Math.abs(
                  inputs.shooterWheelVelocityRadPerSec - requestedState().targetVelocityRadPerSec())
              < toleranceRadPerSec();
      case VOLTAGE, STOP -> true;
    };
  }

  @AutoLogOutput(key = "Shooter/AtSetpoint")
  public boolean isAtSetpoint() {
    double target = setpointRadPerSec();
    return target > 0
        && Math.abs(inputs.shooterWheelVelocityRadPerSec - target) < toleranceRadPerSec();
  }

  @AutoLogOutput(key = "Shooter/ReadyToShoot")
  public boolean isReadyToShoot() {
    double target = setpointRadPerSec();
    if (target <= 0) {
      return false;
    }
    boolean settled = settledLoops * LOOP_PERIOD_SECONDS >= SETTLED_TIME;
    boolean closeEnough = inputs.shooterWheelVelocityRadPerSec >= READY_MIN_FRACTION * target;
    return isAtSetpoint() || (settled && closeEnough);
  }

  public Time getAirTime(Distance distance) {
    return Seconds.of(AIR_TIME_PER_METER * distance.in(Meters) + AIR_TIME_BASE);
  }

  public Supplier<AngularVelocity> calculateSetpoint(Supplier<Distance> distance) {
    return () -> {
      double meters = distance.get().in(Meters);
      double rpm = RPM_CURVE_A * meters * meters + RPM_CURVE_B * meters + RPM_CURVE_C;
      return RPM.of(Math.clamp(rpm, 0.0, MAX_SETPOINT_RPM));
    };
  }

  private static double toleranceRadPerSec() {
    return Units.rotationsPerMinuteToRadiansPerSecond(TOLERANCE_RPM);
  }

  private static double toRpm(double radPerSec) {
    return Units.radiansPerSecondToRotationsPerMinute(radPerSec);
  }
}
