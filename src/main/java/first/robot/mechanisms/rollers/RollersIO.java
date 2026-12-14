package first.robot.mechanisms.rollers;

import static first.robot.mechanisms.rollers.RollersConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.Schematic;
import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface RollersIO extends StateIO<RollersIO.RollersIOInputs, RollersIO.RollersRequest> {
  @AutoLog
  public static class RollersIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  public static enum RollersMode {
    VOLTAGE,
    STOP
  }

  public record RollersRequest(RollersMode mode, double targetPosition, double targetVolts) {
    public static final RollersRequest STOP = new RollersRequest(RollersMode.STOP, 0.0, 0.0);

    public static RollersRequest volts(double volts) {
      return new RollersRequest(RollersMode.VOLTAGE, 0.0, volts);
    }
  }

  class Sim implements RollersIO {
    private static final double DT = 0.02;
    private static final double MAX_SPEED = 10.0;

    private double position = 0.0;
    private double velocity = 0.0;
    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(RollersIOInputs inputs) {
      inputs.connected = true;
      inputs.position = position;
      inputs.velocity = velocity;
      inputs.appliedVolts = appliedVolts;
      inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
    }

    @Override
    public void applyOutputs(RollersRequest request) {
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

  class Real implements RollersIO {
    private final TalonFX motor;

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> statorCurrent;

    public Real() {
      motor = new TalonFX(Schematic.ROLLERS_CAN_ID, Schematic.CAN_BUS);

      var config = new TalonFXConfiguration();
      config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      config.MotorOutput.Inverted =
          MOTOR_INVERTED
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      config.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      motor.getConfigurator().apply(config);

      position = motor.getPosition();
      velocity = motor.getVelocity();
      appliedVolts = motor.getMotorVoltage();
      statorCurrent = motor.getStatorCurrent();

      BaseStatusSignal.setUpdateFrequencyForAll(
          50.0, position, velocity, appliedVolts, statorCurrent);
      motor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(RollersIOInputs inputs) {
      inputs.connected =
          BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent).isOK();
      inputs.position = position.getValueAsDouble() / GEAR_RATIO;
      inputs.velocity = velocity.getValueAsDouble() / GEAR_RATIO;
      inputs.appliedVolts = appliedVolts.getValueAsDouble();
      inputs.currentAmps = statorCurrent.getValueAsDouble();
    }

    @Override
    public void applyOutputs(RollersRequest request) {
      switch (request.mode()) {
        case VOLTAGE -> motor.setVoltage(request.targetVolts());
        case STOP -> motor.stopMotor();
      }
    }
  }
}
