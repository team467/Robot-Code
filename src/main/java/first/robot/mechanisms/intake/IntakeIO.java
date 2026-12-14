package first.robot.mechanisms.intake;

import static first.robot.mechanisms.intake.IntakeConstants.*;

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
import org.wpilib.hardware.discrete.DigitalInput;

public interface IntakeIO extends StateIO<IntakeIO.IntakeIOInputs, IntakeIO.IntakeRequest> {
  @AutoLog
  public static class IntakeIOInputs {
    public boolean limitSwich = false;
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  public static enum IntakeMode {
    POSITION,
    VOLTAGE,
    STOP
  }

  public record IntakeRequest(IntakeMode mode, double targetPosition, double targetVolts) {
    public static final IntakeRequest STOP = new IntakeRequest(IntakeMode.STOP, 0.0, 0.0);

    public static IntakeRequest volts(double volts) {
      return new IntakeRequest(IntakeMode.VOLTAGE, 0.0, volts);
    }

    public static IntakeRequest position(double position) {
      return new IntakeRequest(IntakeMode.POSITION, position, 0.0);
    }
  }

  class Sim implements IntakeIO {
    public boolean limitSwich = false;
    private static final double DT = 0.02;
    private static final double MAX_SPEED = 10.0;

    private double position = 0.0;
    private double velocity = 0.0;
    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
      inputs.limitSwich = limitSwich;
      inputs.connected = true;
      inputs.position = position;
      inputs.velocity = velocity;
      inputs.appliedVolts = appliedVolts;
      inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
    }

    @Override
    public void applyOutputs(IntakeRequest request) {
      switch (request.mode()) {
        case POSITION -> {
          double error = request.targetPosition() - position;
          velocity = Math.clamp(error / DT, -MAX_SPEED, MAX_SPEED);
          appliedVolts = velocity / MAX_SPEED * 12.0;
        }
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

  class Real implements IntakeIO {
    private final DigitalInput limitSwichSensor =
        new DigitalInput(Schematic.INTAKE_LIMIT_SWICH_DIO);
    private final SparkMax motor;
    private final RelativeEncoder encoder;
    private final SparkClosedLoopController controller;

    public Real() {
      motor = new SparkMax(Schematic.CAN_PORT, Schematic.INTAKE_CAN_ID, MotorType.kBrushless);

      var config = new SparkMaxConfig();
      config
          .inverted(MOTOR_INVERTED)
          .idleMode(IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit(CURRENT_LIMIT);
      config.closedLoop.pid(POSITION_KP, POSITION_KI, POSITION_KD);
      motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      encoder = motor.getEncoder();
      controller = motor.getClosedLoopController();
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
      inputs.limitSwich = limitSwichSensor.get();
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
    public void applyOutputs(IntakeRequest request) {
      switch (request.mode()) {
        case POSITION ->
            controller.setSetpoint(
                request.targetPosition() * GEAR_RATIO, SparkLowLevel.ControlType.kPosition);
        case VOLTAGE -> motor.setVoltage(request.targetVolts());
        case STOP -> motor.stopMotor();
      }
    }
  }
}
