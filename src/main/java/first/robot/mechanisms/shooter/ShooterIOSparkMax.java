package first.robot.mechanisms.shooter;

import static first.robot.Schematic.SHOOTER_BOTTOM_LEFT_MOTOR_CAN_ID;
import static first.robot.Schematic.SHOOTER_BOTTOM_RIGHT_MOTOR_CAN_ID;
import static first.robot.Schematic.SHOOTER_TOP_LEFT_MOTOR_CAN_ID;
import static first.robot.Schematic.SHOOTER_TOP_RIGHT_MOTOR_CAN_ID;
import static first.robot.mechanisms.shooter.ShooterConstants.*;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

public class ShooterIOSparkMax implements ShooterIO {
  private final SparkMax topLeftMotor;
  private final SparkMax topRightMotor;
  private final SparkMax bottomLeftMotor;
  private final SparkMax bottomRightMotor;
  private final RelativeEncoder topLeftMotorEncoder;
  private final RelativeEncoder topRightMotorEncoder;
  private final RelativeEncoder bottomLeftMotorEncoder;
  private final RelativeEncoder bottomRightMotorEncoder;

  public ShooterIOSparkMax() {
    topLeftMotor = new SparkMax(CAN_PORT, SHOOTER_TOP_LEFT_MOTOR_CAN_ID, MotorType.kBrushless);
    topRightMotor = new SparkMax(CAN_PORT, SHOOTER_TOP_RIGHT_MOTOR_CAN_ID, MotorType.kBrushless);
    bottomLeftMotor =
        new SparkMax(CAN_PORT, SHOOTER_BOTTOM_LEFT_MOTOR_CAN_ID, MotorType.kBrushless);
    bottomRightMotor =
        new SparkMax(CAN_PORT, SHOOTER_BOTTOM_RIGHT_MOTOR_CAN_ID, MotorType.kBrushless);

    bottomLeftMotor.configure(
        motorConfig(false), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    topLeftMotor.configure(
        motorConfig(true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    bottomRightMotor.configure(
        motorConfig(true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    topRightMotor.configure(
        motorConfig(false), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    topLeftMotorEncoder = topLeftMotor.getEncoder();
    topRightMotorEncoder = topRightMotor.getEncoder();
    bottomLeftMotorEncoder = bottomLeftMotor.getEncoder();
    bottomRightMotorEncoder = bottomRightMotor.getEncoder();
  }

  private static SparkMaxConfig motorConfig(boolean inverted) {
    var config = new SparkMaxConfig();
    config
        .inverted(inverted)
        .idleMode(IDLE_MODE)
        .voltageCompensation(VOLTAGE_COMPENSATION)
        .smartCurrentLimit(CURRENT_LIMIT)
        .secondaryCurrentLimit(CURRENT_LIMIT);
    return config;
  }

  private record MotorReading(
      boolean valid,
      double currentAmps,
      double appliedVolts,
      double busVolts,
      double velocityRadPerSec) {}

  private static MotorReading read(SparkMax motor, RelativeEncoder encoder) {
    var current = motor.getOutputCurrent();
    var bus = motor.getBusVoltage();
    var output = motor.getAppliedOutput();
    var velocity = encoder.getVelocity();
    return new MotorReading(
        current.isValid() && bus.isValid() && output.isValid() && velocity.isValid(),
        current.get(),
        bus.get() * output.get(),
        bus.get(),
        velocity.get() * ENCODER_VELOCITY_CONVERSION);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    MotorReading topLeft = read(topLeftMotor, topLeftMotorEncoder);
    MotorReading topRight = read(topRightMotor, topRightMotorEncoder);
    MotorReading bottomLeft = read(bottomLeftMotor, bottomLeftMotorEncoder);
    MotorReading bottomRight = read(bottomRightMotor, bottomRightMotorEncoder);
    var wheelPosition = topRightMotorEncoder.getPosition();

    inputs.topLeftMotorCurrentAmps = topLeft.currentAmps();
    inputs.topLeftMotorAppliedVolts = topLeft.appliedVolts();
    inputs.topLeftMotorVelocityRadPerSec = topLeft.velocityRadPerSec();

    inputs.topRightMotorCurrentAmps = topRight.currentAmps();
    inputs.topRightMotorAppliedVolts = topRight.appliedVolts();
    inputs.topRightMotorVelocityRadPerSec = topRight.velocityRadPerSec();

    inputs.bottomLeftMotorCurrentAmps = bottomLeft.currentAmps();
    inputs.bottomLeftMotorAppliedVolts = bottomLeft.appliedVolts();
    inputs.bottomLeftMotorVelocityRadPerSec = bottomLeft.velocityRadPerSec();

    inputs.bottomRightMotorCurrentAmps = bottomRight.currentAmps();
    inputs.bottomRightMotorAppliedVolts = bottomRight.appliedVolts();
    inputs.bottomRightMotorVelocityRadPerSec = bottomRight.velocityRadPerSec();

    inputs.connected =
        topLeft.valid()
            && topRight.valid()
            && bottomLeft.valid()
            && bottomRight.valid()
            && wheelPosition.isValid();
    inputs.busVoltage = topRight.busVolts();
    inputs.totalAmps =
        topLeft.currentAmps()
            + topRight.currentAmps()
            + bottomLeft.currentAmps()
            + bottomRight.currentAmps();

    inputs.shooterWheelVelocityRadPerSec = topRight.velocityRadPerSec() / SHOOTER_WHEEL_GEAR_RATIO;
    inputs.shooterWheelPosition =
        wheelPosition.get() * ENCODER_POSITION_CONVERSION / SHOOTER_WHEEL_GEAR_RATIO;
  }

  @Override
  public void applyOutputs(ShooterRequest request) {
    switch (request.mode()) {
      case VOLTAGE -> setAllVolts(request.targetVolts());
      case VELOCITY -> setAllVolts(ShooterIO.feedforwardVolts(request.targetVelocityRadPerSec()));
      case STOP -> {
        topLeftMotor.stopMotor();
        topRightMotor.stopMotor();
        bottomLeftMotor.stopMotor();
        bottomRightMotor.stopMotor();
      }
    }
  }

  private void setAllVolts(double volts) {
    topLeftMotor.setVoltage(volts);
    topRightMotor.setVoltage(volts);
    bottomLeftMotor.setVoltage(volts);
    bottomRightMotor.setVoltage(volts);
  }
}
