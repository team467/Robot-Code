package first.robot.mechanisms.shooter;

import static first.robot.mechanisms.shooter.ShooterConstants.*;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.shooter.ShooterIO.ShooterIOOutputMode;
import first.robot.mechanisms.shooter.ShooterIO.ShooterIOOutputs;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.util.Alert;

public class Shooter implements Mechanism {
  public static enum SysIdDirection {
    FORWARD,
    REVERSE
  }

  private record StateRequest(
      ShooterIOOutputMode mode, double targetVolts, double targetVelocityRadPerSec) {}

  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();
  private final ShooterIOOutputs outputs = new ShooterIOOutputs();

  private final LoggedNetworkNumber tunedKp = new LoggedNetworkNumber("/Tuning/Shooter/KP", KP);

  private double lastWheelVelocity = 0.0;
  private final LinearFilter accelFilter = LinearFilter.movingAverage(5);
  private double wheelAccel = 0.0;
  private int settledLoops = 0;
  private double settleReferenceTarget = 0.0;
  private boolean saturated = false;
  private final Alert saturatedAlert =
      new Alert(
          "shooter-saturated",
          "Shooter is out of voltage headroom (low battery?); shots may fall short",
          Alert.Level.MEDIUM);

  private StateRequest requestedState = new StateRequest(ShooterIOOutputMode.STOP, 0.0, 0.0);
  private AngularVelocity targetSpeed = RadiansPerSecond.of(0);
  private double rampedTarget = 0.0;

  private final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(KS, KV, KA);

  private final SlewRateLimiter targetRamper = new SlewRateLimiter(TARGET_RAMP_RATE);

  private final LoggedNetworkNumber tunedKs = new LoggedNetworkNumber("/Tuning/Shooter/KS", KS);
  private final LoggedNetworkNumber tunedKv = new LoggedNetworkNumber("/Tuning/Shooter/KV", KV);
  private final LoggedNetworkNumber tunedKa = new LoggedNetworkNumber("/Tuning/Shooter/KA", KA);
  private final LoggedNetworkNumber tunedFFScalar =
      new LoggedNetworkNumber("/Tuning/Shooter/FeedForward_Scalar", FF_SCALAR);
  private final LoggedNetworkNumber tunedAConst =
      new LoggedNetworkNumber("/Tuning/Shooter/ACONST", ACONST);
  private final LoggedNetworkNumber tunedBConst =
      new LoggedNetworkNumber("/Tuning/Shooter/BCONST", BCONST);
  private final LoggedNetworkNumber tunedCConst =
      new LoggedNetworkNumber("/Tuning/Shooter/CCONST", CCONST);

  public Shooter(ShooterIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void write(StateRequest request) {
    requestedState = request;
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    wheelAccel =
        accelFilter.calculate((inputs.shooterWheelVelocityRadPerSec - lastWheelVelocity) / 0.02);
    lastWheelVelocity = inputs.shooterWheelVelocityRadPerSec;
    double target = targetSpeed.in(RadiansPerSecond);
    if (Math.abs(wheelAccel) > SETTLED_ACCEL
        || Math.abs(target - settleReferenceTarget) > TOLERANCE) {
      settledLoops = 0;
      settleReferenceTarget = target;
    } else {
      settledLoops++;
    }
    Logger.recordOutput("Shooter/WheelAccelRadPerSec2", wheelAccel);

    double scalar = tunedFFScalar.get();
    feedforward.setKs(tunedKs.get() * scalar);
    feedforward.setKv(tunedKv.get() * scalar);
    feedforward.setKa(tunedKa.get() * scalar);
  }


  public void applyOutputs() {
    outputs.mode = requestedState.mode();
    outputs.targetVelocityRadPerSec = requestedState.targetVelocityRadPerSec();

    if (requestedState.mode() == ShooterIOOutputMode.VELOCITY) {
      rampedTarget = targetRamper.calculate(requestedState.targetVelocityRadPerSec());

      double ff = feedforward.calculate(rampedTarget);
      double feedback = tunedKp.get() * (rampedTarget - inputs.shooterWheelVelocityRadPerSec);
      double voltage = Math.clamp(ff + feedback, -MAX_VOLTAGE, MAX_VOLTAGE);
      outputs.targetVolts = voltage;

      saturated = Math.abs(voltage) >= inputs.busVoltage - SATURATION_MARGIN_VOLTS;

      Logger.recordOutput("Shooter/FFVoltage", ff);
      Logger.recordOutput("Shooter/FeedbackVoltage", feedback);
      Logger.recordOutput("Shooter/CommandedVoltage", voltage);
      Logger.recordOutput("Shooter/RampedTargetRadPerSec", rampedTarget);
    } else {
      outputs.targetVolts = requestedState.targetVolts();
      saturated = false;
    }
    Logger.recordOutput("Shooter/Setpoint", targetSpeed.in(RadiansPerSecond));
    Logger.recordOutput("Shooter/Saturated", saturated);
    saturatedAlert.set(saturated && !isAtSetpoint());

    io.applyOutputs(outputs);
  }

  // Actions

  public void setTargetVelocity(AngularVelocity velocity) {
    targetSpeed = velocity;
    write(new StateRequest(ShooterIOOutputMode.VELOCITY, 0.0, velocity.in(RadiansPerSecond)));
  }

  public void setVoltage(double volts) {
    write(new StateRequest(ShooterIOOutputMode.VOLTAGE, volts, 0.0));
  }

  public void stop() {
    targetSpeed = RadiansPerSecond.of(0);
    rampedTarget = 0.0;
    targetRamper.reset(0.0);
    write(new StateRequest(ShooterIOOutputMode.STOP, 0.0, 0.0));
  }

  // State

  @AutoLogOutput(key = "Shooter/AtSetpoint")
  public boolean isAtSetpoint() {
    return Math.abs(inputs.shooterWheelVelocityRadPerSec - targetSpeed.in(RadiansPerSecond))
            < TOLERANCE
        && targetSpeed.gt(RadiansPerSecond.of(0));
  }

  @AutoLogOutput(key = "Shooter/ReadyToShoot")
  public boolean isReadyToShoot() {
    double target = targetSpeed.in(RadiansPerSecond);
    if (target <= 0) {
      return false;
    }
    boolean settled = settledLoops * 0.02 >= SETTLED_TIME;
    boolean closeEnough = inputs.shooterWheelVelocityRadPerSec >= READY_MIN_FRACTION * target;
    return isAtSetpoint() || (settled && closeEnough);
  }

  public boolean isSaturated() {
    return saturated;
  }

  public Time getAirTimeSeconds(Distance distance) {
    return Seconds.of(0.0617 * distance.in(Meters) + 0.872);
  }

  public Supplier<AngularVelocity> calculateSetpoint(Supplier<Distance> distance) {
    return () -> {
      double meters = distance.get().in(Meters);
      double rpm =
          tunedAConst.get() * Math.pow(meters, 2) + tunedBConst.get() * meters + tunedCConst.get();
      return RPM.of(Math.min(rpm, MAX_SETPOINT_RPM));
    };
  }

  public AngularVelocity getSetpoint() {
    return targetSpeed;
  }
}
