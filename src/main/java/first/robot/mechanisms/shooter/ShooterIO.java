package first.robot.mechanisms.shooter;

import static first.robot.mechanisms.shooter.ShooterConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Schematic;
import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.filter.SlewRateLimiter;

public interface ShooterIO extends StateIO<ShooterIO.ShooterIOInputs, ShooterIO.ShooterRequest> {
  @AutoLog
  public static class ShooterIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  public static enum ShooterMode {
    VELOCITY,
    VOLTAGE,
    STOP
  }

  public record ShooterRequest(ShooterMode mode, double targetVelocity, double targetVolts) {
    public static final ShooterRequest STOP = new ShooterRequest(ShooterMode.STOP, 0.0, 0.0);

    public static ShooterRequest volts(double volts) {
      return new ShooterRequest(ShooterMode.VOLTAGE, 0.0, volts);
    }

    public static ShooterRequest velocity(double velocity) {
      return new ShooterRequest(ShooterMode.VELOCITY, velocity, 0.0);
    }
  }

  class Sim implements ShooterIO {
    private final SlewRateLimiter voltsLimiter = new SlewRateLimiter(VOLTAGE_SLEW_RATE);
    private final SlewRateLimiter velocityLimiter = new SlewRateLimiter(VELOCITY_SLEW_RATE);
    private static final double DT = 0.02;
    private static final double MAX_SPEED = 100.0;
    private static final double MAX_ACCELERATION = 200.0;

    private double position = 0.0;
    private double velocity = 0.0;
    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
      inputs.connected = true;
      inputs.position = position;
      inputs.velocity = velocity;
      inputs.appliedVolts = appliedVolts;
      inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
    }

    @Override
    public void applyOutputs(ShooterRequest request) {
      double volts = rampedVolts(request);
      double targetVelocity = rampedVelocity(request);
      switch (request.mode()) {
        case VELOCITY -> {
          double target = Math.clamp(targetVelocity, -MAX_SPEED, MAX_SPEED);
          double step = MAX_ACCELERATION * DT;
          velocity += Math.clamp(target - velocity, -step, step);
          appliedVolts = velocity / MAX_SPEED * 12.0;
        }
        case VOLTAGE -> {
          appliedVolts = Math.clamp(volts, -12.0, 12.0);
          velocity = appliedVolts / 12.0 * MAX_SPEED;
        }
        case STOP -> {
          appliedVolts = 0.0;
          velocity = 0.0;
        }
      }
      position += velocity * DT;
    }

    private double rampedVolts(ShooterRequest request) {
      if (request.mode() != ShooterMode.VOLTAGE) {
        voltsLimiter.reset(0.0);
        return 0.0;
      }
      return voltsLimiter.calculate(request.targetVolts());
    }

    private double rampedVelocity(ShooterRequest request) {
      if (request.mode() != ShooterMode.VELOCITY) {
        velocityLimiter.reset(velocity);
        return 0.0;
      }
      return velocityLimiter.calculate(request.targetVelocity());
    }
  }

  class Real implements ShooterIO {
    private final SlewRateLimiter voltsLimiter = new SlewRateLimiter(VOLTAGE_SLEW_RATE);
    private final SlewRateLimiter velocityLimiter = new SlewRateLimiter(VELOCITY_SLEW_RATE);
    private double measuredVelocity = 0.0;

    private final SparkMax motor;
    private final SparkMax motor2;
    private final SparkMax motor3;
    private final SparkMax motor4;
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;

    public Real() {
      motor = new SparkMax(Schematic.CAN_PORT, Schematic.SHOOTER_1_CAN_ID, MotorType.kBrushless);

      var config = new SparkMaxConfig();
      config
          .inverted(MOTOR_1_INVERTED)
          .idleMode(IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit(CURRENT_LIMIT);
      config.closedLoop.pid(VELOCITY_KP / 60.0, 0.0, VELOCITY_KD / 60.0);
      config.closedLoop.feedForward.kS(FEEDFORWARD_KS);
      config.closedLoop.feedForward.kV(FEEDFORWARD_KV / 60.0);
      motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      motor2 = new SparkMax(Schematic.CAN_PORT, Schematic.SHOOTER_2_CAN_ID, MotorType.kBrushless);
      var config2 = new SparkMaxConfig();
      config2
          .idleMode(IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit(CURRENT_LIMIT)
          .follow(motor, MOTOR_2_OPPOSES_MOTOR_1);
      motor2.configure(config2, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      motor3 = new SparkMax(Schematic.CAN_PORT, Schematic.SHOOTER_3_CAN_ID, MotorType.kBrushless);
      var config3 = new SparkMaxConfig();
      config3
          .idleMode(IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit(CURRENT_LIMIT)
          .follow(motor, MOTOR_3_OPPOSES_MOTOR_1);
      motor3.configure(config3, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      motor4 = new SparkMax(Schematic.CAN_PORT, Schematic.SHOOTER_4_CAN_ID, MotorType.kBrushless);
      var config4 = new SparkMaxConfig();
      config4
          .idleMode(IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit(CURRENT_LIMIT)
          .follow(motor, MOTOR_4_OPPOSES_MOTOR_1);
      motor4.configure(config4, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      encoder = motor.getEncoder();
      controller = motor.getClosedLoopController();
    }

    @Override
    public void updateInputs(ShooterIOInputs inputs) {
      var position = encoder.getPosition();
      var velocity = encoder.getVelocity();
      var appliedOutput = motor.getAppliedOutput();
      var busVoltage = motor.getBusVoltage();
      var current = motor.getOutputCurrent();
      inputs.connected =
          position.isValid()
              && velocity.isValid()
              && appliedOutput.isValid()
              && busVoltage.isValid()
              && current.isValid();
      inputs.position = position.get() / GEAR_RATIO;
      inputs.velocity = velocity.get() / 60.0 / GEAR_RATIO;
      measuredVelocity = inputs.velocity;
      inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
      inputs.currentAmps = current.get();

      var current2 = motor2.getOutputCurrent();
      inputs.connected &= current2.isValid();
      inputs.currentAmps += current2.get();

      var current3 = motor3.getOutputCurrent();
      inputs.connected &= current3.isValid();
      inputs.currentAmps += current3.get();

      var current4 = motor4.getOutputCurrent();
      inputs.connected &= current4.isValid();
      inputs.currentAmps += current4.get();
    }

    @Override
    public void applyOutputs(ShooterRequest request) {
      double volts = rampedVolts(request);
      double targetVelocity = rampedVelocity(request);
      switch (request.mode()) {
        case VELOCITY ->
            controller.setSetpoint(
                targetVelocity * GEAR_RATIO * 60.0, SparkLowLevel.ControlType.kVelocity);
        case VOLTAGE -> motor.setVoltage(volts);
        case STOP -> motor.stopMotor();
      }
    }

    private double rampedVolts(ShooterRequest request) {
      if (request.mode() != ShooterMode.VOLTAGE) {
        voltsLimiter.reset(0.0);
        return 0.0;
      }
      return voltsLimiter.calculate(request.targetVolts());
    }

    private double rampedVelocity(ShooterRequest request) {
      if (request.mode() != ShooterMode.VELOCITY) {
        velocityLimiter.reset(measuredVelocity);
        return 0.0;
      }
      return velocityLimiter.calculate(request.targetVelocity());
    }
  }
}
