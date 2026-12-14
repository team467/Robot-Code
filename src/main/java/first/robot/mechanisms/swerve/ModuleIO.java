package first.robot.mechanisms.swerve;

import static first.robot.Schematic.CAN_BUS;
import static first.robot.Schematic.CAN_PORT;
import static first.robot.mechanisms.swerve.DriveConstants.*;
import static first.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.Constants;
import first.robot.util.tunable.TunableWatchdog;
import java.util.Queue;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public double drivePositionRad = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public Rotation2d turnPosition = Rotation2d.ZERO;
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    public double turnPositionAbsolute = 0.0;

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  public default void updateInputs(ModuleIOInputs inputs) {}

  public default void setDriveOpenLoop(double output) {}

  public default void setTurnOpenLoop(double output) {}

  public default void setDriveVelocity(double velocityRadPerSec) {}

  public default void setTurnPosition(Rotation2d rotation) {}

  class Sim implements ModuleIO {
    private static final double DRIVE_MOI = 0.025;
    private static final double TURN_MOI = 0.004;
    private static final double MAX_VOLTS = 12.0;

    private final DCMotorSim driveSim;
    private final DCMotorSim turnSim;

    private boolean driveClosedLoop = false;
    private boolean turnClosedLoop = false;
    private final PIDController driveController = new PIDController(DRIVE_SIM_P, 0, DRIVE_SIM_D);
    private final PIDController turnController = new PIDController(TURN_SIM_P, 0, TURN_SIM_D);
    private double driveFFVolts = 0.0;
    private double driveAppliedVolts = 0.0;
    private double turnAppliedVolts = 0.0;

    public Sim() {
      driveSim =
          new DCMotorSim(
              Models.singleJointedArmFromPhysicalConstants(
                  DRIVE_GEARBOX, DRIVE_MOI, DRIVE_MOTOR_REDUCTION),
              DRIVE_GEARBOX);
      turnSim =
          new DCMotorSim(
              Models.singleJointedArmFromPhysicalConstants(
                  TURN_GEARBOX, TURN_MOI, TURN_MOTOR_REDUCTION),
              TURN_GEARBOX);

      turnController.enableContinuousInput(-Math.PI, Math.PI);

      TunableWatchdog.watch(
          "Simulated swerve module",
          () -> new double[] {DRIVE_SIM_P, DRIVE_SIM_D, TURN_SIM_P, TURN_SIM_D},
          this::applyGains);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      if (driveClosedLoop) {
        driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
      } else {
        driveController.reset();
      }
      if (turnClosedLoop) {
        turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
      } else {
        turnController.reset();
      }

      driveSim.setInputVoltage(Math.clamp(driveAppliedVolts, -MAX_VOLTS, MAX_VOLTS));
      turnSim.setInputVoltage(Math.clamp(turnAppliedVolts, -MAX_VOLTS, MAX_VOLTS));
      driveSim.update(Constants.LOOP_PERIOD_SECONDS);
      turnSim.update(Constants.LOOP_PERIOD_SECONDS);

      inputs.driveConnected = true;
      inputs.drivePositionRad = driveSim.getAngularPosition();
      inputs.driveVelocityRadPerSec = driveSim.getAngularVelocity();
      inputs.driveAppliedVolts = driveAppliedVolts;
      inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDraw());

      inputs.turnConnected = true;
      inputs.turnPosition = new Rotation2d(turnSim.getAngularPosition());
      inputs.turnVelocityRadPerSec = turnSim.getAngularVelocity();
      inputs.turnAppliedVolts = turnAppliedVolts;
      inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDraw());

      inputs.odometryTimestamps = new double[] {Timer.getMonotonicTimestamp()};
      inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
      inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
    }

    @Override
    public void setDriveOpenLoop(double output) {
      driveClosedLoop = false;
      driveAppliedVolts = output;
    }

    @Override
    public void setTurnOpenLoop(double output) {
      turnClosedLoop = false;
      turnAppliedVolts = output;
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
      driveClosedLoop = true;
      driveFFVolts =
          DRIVE_SIM_KS * Math.signum(velocityRadPerSec) + DRIVE_SIM_KV * velocityRadPerSec;
      driveController.setSetpoint(velocityRadPerSec);
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
      turnClosedLoop = true;
      turnController.setSetpoint(rotation.getRadians());
    }

    private void applyGains() {
      driveController.setPID(DRIVE_SIM_P, 0, DRIVE_SIM_D);
      turnController.setPID(TURN_SIM_P, 0, TURN_SIM_D);
    }
  }

  class Real implements ModuleIO {
    private static final double TUNING_TIMEOUT_SECONDS = 0.05;

    private static final double MAX_TURN_VOLTS = 12.0;

    private final Rotation2d zeroRotation;

    private final TalonFX driveTalon;
    private final SparkMax turnSpark;
    private final CANcoder cancoder;

    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final VelocityVoltage velocityVoltageRequest = new VelocityVoltage(0.0);
    private final TorqueCurrentFOC torqueCurrentRequest = new TorqueCurrentFOC(0);
    private final VelocityTorqueCurrentFOC velocityTorqueCurrentRequest =
        new VelocityTorqueCurrentFOC(0.0);

    private final PIDController turnController = new PIDController(TURN_KP, 0.0, TURN_KD);
    private Rotation2d turnPosition = Rotation2d.ZERO;
    private boolean turnClosedLoop = false;

    private final StatusSignal<Angle> drivePosition;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveCurrent;

    private final StatusSignal<Angle> turnAbsolutePosition;
    private final StatusSignal<AngularVelocity> turnVelocity;

    private final Queue<Double> timestampQueue;
    private final Queue<Double> drivePositionQueue;
    private final Queue<Double> turnPositionQueue;

    private final Debouncer driveConnectedDebounce =
        new Debouncer(0.5, Debouncer.DebounceType.RISING);
    private final Debouncer turnConnectedDebounce =
        new Debouncer(0.5, Debouncer.DebounceType.RISING);

    public Real(int module) {
      ModuleHardware hardware = MODULES[module];
      zeroRotation = hardware.zeroRotation();
      driveTalon = new TalonFX(hardware.driveCanId(), CAN_BUS);
      turnSpark = new SparkMax(CAN_PORT, hardware.turnCanId(), MotorType.kBrushless);
      cancoder = new CANcoder(hardware.encoderCanId(), CAN_BUS);

      var driveConfig = new TalonFXConfiguration();
      driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
      driveConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
      driveConfig.Feedback.SensorToMechanismRatio = DRIVE_MOTOR_REDUCTION;
      driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = DRIVE_MOTOR_CURRENT_LIMIT;
      driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -DRIVE_MOTOR_CURRENT_LIMIT;
      driveConfig.CurrentLimits.StatorCurrentLimit = DRIVE_MOTOR_CURRENT_LIMIT;
      driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
      driveConfig.withSlot0(driveGains());
      tryUntilOk(5, () -> driveTalon.getConfigurator().apply(driveConfig, 0.25));
      tryUntilOk(5, () -> driveTalon.setPosition(0.0, 0.25));

      var turnConfig = new SparkMaxConfig();
      turnConfig
          .inverted(TURN_INVERTED)
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(TURN_MOTOR_CURRENT_LIMIT)
          .voltageCompensation(MAX_TURN_VOLTS);
      turnSpark.configure(
          turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

      var cancoderConfig = new CANcoderConfiguration();
      cancoderConfig.MagnetSensor.MagnetOffset = 0.0;
      cancoderConfig.MagnetSensor.SensorDirection =
          TURN_ENCODER_INVERTED
              ? SensorDirectionValue.Clockwise_Positive
              : SensorDirectionValue.CounterClockwise_Positive;
      tryUntilOk(5, () -> cancoder.getConfigurator().apply(cancoderConfig, 0.25));

      drivePosition = driveTalon.getPosition();
      driveVelocity = driveTalon.getVelocity();
      driveAppliedVolts = driveTalon.getMotorVoltage();
      driveCurrent = driveTalon.getStatorCurrent();
      turnAbsolutePosition = cancoder.getAbsolutePosition();
      turnVelocity = cancoder.getVelocity();

      timestampQueue = OdometryThread.getInstance().makeTimestampQueue();
      drivePositionQueue = OdometryThread.getInstance().registerSignal(drivePosition);
      turnPositionQueue = OdometryThread.getInstance().registerSignal(turnAbsolutePosition);

      BaseStatusSignal.setUpdateFrequencyForAll(
          ODOMETRY_FREQUENCY, drivePosition, turnAbsolutePosition);
      BaseStatusSignal.setUpdateFrequencyForAll(
          50.0, driveVelocity, driveAppliedVolts, driveCurrent, turnVelocity);
      ParentDevice.optimizeBusUtilizationForAll(driveTalon, cancoder);

      turnController.enableContinuousInput(TURN_PID_MIN_INPUT, TURN_PID_MAX_INPUT);

      TunableWatchdog.watch(
          "Swerve module " + module,
          () -> new double[] {DRIVE_KP, DRIVE_KD, DRIVE_KS, DRIVE_KV, DRIVE_KA, TURN_KP, TURN_KD},
          this::sendGains);
    }

    private static Slot0Configs driveGains() {
      var gains = new Slot0Configs();
      gains.kP = DRIVE_KP;
      gains.kI = 0;
      gains.kD = DRIVE_KD;
      gains.kS = DRIVE_KS;
      gains.kV = DRIVE_KV;
      gains.kA = DRIVE_KA;
      gains.StaticFeedforwardSign = StaticFeedforwardSignValue.UseClosedLoopSign;
      return gains;
    }

    private boolean sendGains() {
      turnController.setPID(TURN_KP, 0.0, TURN_KD);
      return driveTalon.getConfigurator().apply(driveGains(), TUNING_TIMEOUT_SECONDS).isOK();
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      var driveStatus =
          BaseStatusSignal.refreshAll(
              drivePosition, driveVelocity, driveAppliedVolts, driveCurrent);
      var turnStatus = BaseStatusSignal.refreshAll(turnAbsolutePosition, turnVelocity);

      inputs.driveConnected = driveConnectedDebounce.calculate(driveStatus.isOK());
      inputs.drivePositionRad = Units.rotationsToRadians(drivePosition.getValueAsDouble());
      inputs.driveVelocityRadPerSec = Units.rotationsToRadians(driveVelocity.getValueAsDouble());
      inputs.driveAppliedVolts = driveAppliedVolts.getValueAsDouble();
      inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

      var appliedOutput = turnSpark.getAppliedOutput();
      var busVoltage = turnSpark.getBusVoltage();
      var outputCurrent = turnSpark.getOutputCurrent();
      boolean sparkOk = appliedOutput.isValid() && busVoltage.isValid() && outputCurrent.isValid();
      inputs.turnConnected = turnConnectedDebounce.calculate(turnStatus.isOK() && sparkOk);
      inputs.turnPositionAbsolute =
          Units.rotationsToRadians(turnAbsolutePosition.getValueAsDouble());
      turnPosition = new Rotation2d(inputs.turnPositionAbsolute).minus(zeroRotation);
      inputs.turnPosition = turnPosition;
      inputs.turnVelocityRadPerSec = Units.rotationsToRadians(turnVelocity.getValueAsDouble());
      if (sparkOk) {
        inputs.turnAppliedVolts = appliedOutput.get() * busVoltage.get();
        inputs.turnCurrentAmps = outputCurrent.get();
      }

      if (turnClosedLoop) {
        runTurnPID();
      }

      inputs.odometryTimestamps =
          timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
      inputs.odometryDrivePositionsRad =
          drivePositionQueue.stream()
              .mapToDouble((Double value) -> Units.rotationsToRadians(value))
              .toArray();
      inputs.odometryTurnPositions =
          turnPositionQueue.stream()
              .map((Double value) -> Rotation2d.fromRotations(value).minus(zeroRotation))
              .toArray(Rotation2d[]::new);
      timestampQueue.clear();
      drivePositionQueue.clear();
      turnPositionQueue.clear();
    }

    @Override
    public void setDriveOpenLoop(double output) {
      driveTalon.setControl(
          switch (DRIVE_CLOSED_LOOP_OUTPUT) {
            case Voltage -> voltageRequest.withOutput(output);
            case TorqueCurrentFOC -> torqueCurrentRequest.withOutput(output);
          });
    }

    @Override
    public void setTurnOpenLoop(double output) {
      turnClosedLoop = false;
      turnSpark.setVoltage(output);
    }

    @Override
    public void setDriveVelocity(double velocityRadPerSec) {
      double velocityRotPerSec = Units.radiansToRotations(velocityRadPerSec);
      driveTalon.setControl(
          switch (DRIVE_CLOSED_LOOP_OUTPUT) {
            case Voltage -> velocityVoltageRequest.withVelocity(velocityRotPerSec);
            case TorqueCurrentFOC -> velocityTorqueCurrentRequest.withVelocity(velocityRotPerSec);
          });
    }

    @Override
    public void setTurnPosition(Rotation2d rotation) {
      turnClosedLoop = true;
      turnController.setSetpoint(rotation.getRadians());
      runTurnPID();
    }

    private void runTurnPID() {
      double volts = turnController.calculate(turnPosition.getRadians());
      turnSpark.setVoltage(Math.clamp(volts, -MAX_TURN_VOLTS, MAX_TURN_VOLTS));
    }
  }
}
