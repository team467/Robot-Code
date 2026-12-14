package first.robot.mechanisms.floor;

import static first.robot.mechanisms.floor.FloorConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Schematic;
import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface FloorIO extends StateIO<FloorIO.FloorIOInputs, FloorIO.FloorRequest> {
  @AutoLog
  public static class FloorIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  public static enum FloorMode {
    VOLTAGE,
    STOP
  }

  public record FloorRequest(FloorMode mode, double targetPosition, double targetVolts) {
    public static final FloorRequest STOP = new FloorRequest(FloorMode.STOP, 0.0, 0.0);

    public static FloorRequest volts(double volts) {
      return new FloorRequest(FloorMode.VOLTAGE, 0.0, volts);
    }
  }

  class Sim implements FloorIO {
    private static final double DT = 0.02;
    private static final double MAX_SPEED = 10.0;

    private double position = 0.0;
    private double velocity = 0.0;
    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(FloorIOInputs inputs) {
      inputs.connected = true;
      inputs.position = position;
      inputs.velocity = velocity;
      inputs.appliedVolts = appliedVolts;
      inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
    }

    @Override
    public void applyOutputs(FloorRequest request) {
      switch (request.mode()) {
        case VOLTAGE -> {
          appliedVolts = Math.clamp(request.targetVolts(), -12.0, 12.0);
          velocity = appliedVolts / 12.0 * MAX_SPEED;
        }
        case STOP -> {
          appliedVolts = 0.0;
          velocity = 0.0;
        }
      }
      position += velocity * DT;
    }
  }

  class Real implements FloorIO {
    private final SparkMax motor;
    private final RelativeEncoder encoder;

    public Real() {
      motor = new SparkMax(Schematic.CAN_PORT, Schematic.FLOOR_CAN_ID, MotorType.kBrushless);

      var config = new SparkMaxConfig();
      config.inverted(MOTOR_INVERTED).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT);
      motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      encoder = motor.getEncoder();
    }

    @Override
    public void updateInputs(FloorIOInputs inputs) {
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
      inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
      inputs.currentAmps = current.get();
    }

    @Override
    public void applyOutputs(FloorRequest request) {
      switch (request.mode()) {
        case VOLTAGE -> motor.setVoltage(request.targetVolts());
        case STOP -> motor.stopMotor();
      }
    }
  }
}
