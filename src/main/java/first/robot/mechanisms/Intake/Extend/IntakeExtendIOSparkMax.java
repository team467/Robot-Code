package first.robot.mechanisms.intake.extend;

import static first.robot.mechanisms.intake.IntakeConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.*;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Schematic;
import first.robot.util.tunable.TunableWatchdog;
import org.wpilib.hardware.discrete.DigitalInput;

public class IntakeExtendIOSparkMax implements IntakeExtendIO {
  private final SparkMax extendMotor;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;
  private final DigitalInput limitSwitch;

  public IntakeExtendIOSparkMax() {
    extendMotor =
        new SparkMax(
            Schematic.CAN_PORT, Schematic.INTAKE_EXTEND_CAN_ID, SparkLowLevel.MotorType.kBrushless);

    var extendConfig = new SparkMaxConfig();
    extendConfig
        .inverted(false)
        .idleMode(SparkBaseConfig.IdleMode.kCoast)
        .voltageCompensation(12)
        .smartCurrentLimit(EXTEND_CURRENT_LIMIT)
        .closedLoop
        .pid(PID_P, PID_I, PID_D)
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .allowedClosedLoopError(0.5, ClosedLoopSlot.kSlot0);

    extendMotor.configure(
        extendConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder = extendMotor.getEncoder();
    controller = extendMotor.getClosedLoopController();
    limitSwitch = new DigitalInput(EXTEND_LIMIT_ID);

    TunableWatchdog.watch("Intake arm", () -> new double[] {PID_P, PID_I, PID_D}, this::sendGains);
  }

  @Override
  public void updateInputs(IntakeExtendIOInputs inputs) {
    var position = encoder.getPosition();
    var velocity = encoder.getVelocity();
    var appliedOutput = extendMotor.getAppliedOutput();
    var busVoltage = extendMotor.getBusVoltage();
    var current = extendMotor.getOutputCurrent();
    var temperature = extendMotor.getMotorTemperature();
    inputs.connected =
        position.isValid()
            && velocity.isValid()
            && appliedOutput.isValid()
            && busVoltage.isValid()
            && current.isValid();
    inputs.position = position.get();
    inputs.velocity = velocity.get() / 60.0;
    inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
    inputs.outputCurrentAmps = current.get();
    inputs.temperatureCelsius = temperature.get();
    inputs.limitSwitchPressed = limitSwitch.get();
  }

  @Override
  public void applyOutputs(IntakeExtendRequest request) {
    switch (request.mode()) {
      case POSITION ->
          controller.setSetpoint(request.targetPosition(), SparkLowLevel.ControlType.kPosition);
      case VOLTAGE -> extendMotor.setVoltage(request.targetVolts());
      case STOP -> extendMotor.stopMotor();
    }
  }

  @Override
  public void resetPosition() {
    encoder.setPosition(0.0);
  }

  private boolean sendGains() {
    var gains = new SparkMaxConfig();
    gains.closedLoop.pid(PID_P, PID_I, PID_D);
    return extendMotor.configure(
            gains, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters)
        == REVLibError.kOk;
  }
}
