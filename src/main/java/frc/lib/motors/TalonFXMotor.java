package frc.lib.motors;

import static frc.lib.utils.PhoenixUtil.tryUntilOk;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * A Kraken/Falcon on a TalonFX (plus any followers). Same idea as {@link SparkMaxMotor}: config,
 * control, sim and logging all in here.
 *
 * <p>The gear ratio goes into SensorToMechanismRatio so phoenix does the conversion and the gains
 * in the config are per mechanism rotation.
 */
@Logged(strategy = Strategy.OPT_IN)
public class TalonFXMotor implements Motor {

  private final MotorConfig config;
  private final CANBus canBus;

  @Logged(name = "Leader")
  private final TalonFX talon;

  private final List<TalonFX> followers = new ArrayList<>();

  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0);
  private final PositionVoltage positionRequest = new PositionVoltage(0.0);

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Voltage> voltageSignal;
  private final StatusSignal<Current> currentSignal;
  private final StatusSignal<Temperature> tempSignal;

  private MotorSim sim = null;

  @Logged(name = "Control Mode")
  private ControlMode mode = ControlMode.STOPPED;

  /** Rotations for position mode, RPM for velocity mode, volts for voltage mode. */
  @Logged(name = "Setpoint")
  private double setpoint = 0.0;

  @Logged(name = "Position (rot)")
  private double positionRotations = 0.0;

  @Logged(name = "Velocity (RPM)")
  private double velocityRpm = 0.0;

  @Logged(name = "Temperature (C)")
  private double tempCelsius = 0.0;

  @Logged(name = "Connected")
  private boolean connected = true;

  public TalonFXMotor(MotorConfig config) {
    this.config = config;
    canBus = phoenixBus(config.canPort);

    talon = new TalonFX(config.id, canBus);
    for (var follower : config.followers) {
      followers.add(new TalonFX(follower.id(), canBus));
    }

    applyConfig();
    tryUntilOk(5, () -> talon.setPosition(0.0, 0.25));

    positionSignal = talon.getPosition();
    velocitySignal = talon.getVelocity();
    voltageSignal = talon.getMotorVoltage();
    currentSignal = talon.getStatorCurrent();
    tempSignal = talon.getDeviceTemp();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, positionSignal, velocitySignal, voltageSignal, currentSignal, tempSignal);
    ParentDevice.optimizeBusUtilizationForAll(talon);

    if (RobotBase.isSimulation()) {
      sim = new MotorSim(DCMotor.getKrakenX60(1 + followers.size()), config);
    }

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  /**
   * CANPort.value isnt the bus number phoenix wants (CAN_D0.value isnt 0), so go off the number in
   * the name instead. CAN_S2 and CAN_D2 both end up on systemcore bus 2.
   */
  private static CANBus phoenixBus(CANPort port) {
    return CANBus.systemcore(Integer.parseInt(port.name().substring("CAN_X".length())));
  }

  private void periodic() {
    if (sim != null) {
      var simState = talon.getSimState();
      simState.setSupplyVoltage(RoboRioSim.getVInVoltage());
      sim.update(simState.getMotorVoltage());
      // sim state is rotor side so undo the gear ratio
      simState.setRawRotorPosition(sim.positionRotations() * config.gearRatio);
      simState.setRotorVelocity(sim.velocityRps() * config.gearRatio);
    }

    connected =
        BaseStatusSignal.refreshAll(
                positionSignal, velocitySignal, voltageSignal, currentSignal, tempSignal)
            .isOK();
    positionRotations = positionSignal.getValueAsDouble();
    velocityRpm = velocitySignal.getValueAsDouble() * 60.0;
    tempCelsius = tempSignal.getValueAsDouble();
  }

  @Override
  public void setVoltage(Voltage volts) {
    mode = ControlMode.VOLTAGE;
    setpoint = volts.in(Volts);
    talon.setControl(voltageRequest.withOutput(setpoint));
  }

  @Override
  public void setVelocity(AngularVelocity velocity) {
    mode = ControlMode.VELOCITY;
    setpoint = velocity.in(RPM);
    talon.setControl(velocityRequest.withVelocity(velocity.in(RotationsPerSecond)));
  }

  @Override
  public void setPosition(Angle position) {
    mode = ControlMode.POSITION;
    setpoint = position.in(Rotations);
    talon.setControl(positionRequest.withPosition(setpoint));
  }

  @Override
  public void stop() {
    mode = ControlMode.STOPPED;
    setpoint = 0.0;
    talon.stopMotor();
  }

  @Override
  public void resetPosition(Angle position) {
    tryUntilOk(5, () -> talon.setPosition(position.in(Rotations), 0.25));
    if (sim != null) {
      sim.setPositionRotations(position.in(Rotations));
    }
    positionRotations = position.in(Rotations);
  }

  @Override
  public Angle getPosition() {
    return Rotations.of(positionRotations);
  }

  @Override
  public AngularVelocity getVelocity() {
    return RPM.of(velocityRpm);
  }

  @Override
  public Voltage getAppliedVoltage() {
    return voltageSignal.getValue();
  }

  @Override
  public Current getCurrent() {
    return currentSignal.getValue();
  }

  @Override
  public ControlMode getControlMode() {
    return mode;
  }

  @Override
  @Logged(name = "At Setpoint")
  public boolean atSetpoint() {
    return switch (mode) {
      case VELOCITY -> Math.abs(velocityRpm - setpoint) <= config.velocityTolerance.in(RPM);
      case POSITION ->
          Math.abs(positionRotations - setpoint) <= config.positionTolerance.in(Rotations);
      default -> false;
    };
  }

  @Override
  public boolean isConnected() {
    return connected;
  }

  @Override
  public MotorConfig getConfig() {
    return config;
  }

  @Override
  public void applyConfig() {
    var talonConfig = new TalonFXConfiguration();
    talonConfig.MotorOutput.Inverted =
        config.inverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    talonConfig.MotorOutput.NeutralMode =
        config.brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    talonConfig.CurrentLimits.StatorCurrentLimit = config.currentLimit.in(Amps);
    talonConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    talonConfig.Feedback.SensorToMechanismRatio = config.gearRatio;
    talonConfig.Slot0.kP = config.kP;
    talonConfig.Slot0.kI = config.kI;
    talonConfig.Slot0.kD = config.kD;
    talonConfig.Slot0.kS = config.kS;
    talonConfig.Slot0.kV = config.kV;
    talonConfig.Slot0.kA = config.kA;
    talonConfig.Slot0.kG = config.kG;
    tryUntilOk(5, () -> talon.getConfigurator().apply(talonConfig, 0.25));

    // followers just need the basics, direction comes from the follow request
    var followerConfig = new TalonFXConfiguration();
    followerConfig.MotorOutput.NeutralMode = talonConfig.MotorOutput.NeutralMode;
    followerConfig.CurrentLimits.StatorCurrentLimit = config.currentLimit.in(Amps);
    followerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    for (int i = 0; i < followers.size(); i++) {
      var follower = followers.get(i);
      var alignment =
          config.followers.get(i).opposed()
              ? MotorAlignmentValue.Opposed
              : MotorAlignmentValue.Aligned;
      tryUntilOk(5, () -> follower.getConfigurator().apply(followerConfig, 0.25));
      follower.setControl(new Follower(config.id, alignment));
    }
  }
}
