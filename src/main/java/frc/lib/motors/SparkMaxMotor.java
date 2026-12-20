package frc.lib.motors;

import static frc.lib.utils.SparkUtil.tryUntilOk;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import java.util.ArrayList;
import java.util.List;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * A NEO on a SparkMax (plus any followers). Does all the config, control, sim and logging so the
 * subsystem only has to say what it wants the motor to do.
 *
 * <p>Logging is through epilogue, just put this as a field in a {@code @Logged} subsystem. The raw
 * SparkMax gets logged by {@link frc.robot.loggers.SparkLogger} (temp, volts, amps, rotor stuff)
 * and this class adds the mechanism side values + setpoint on top.
 */
@Logged(strategy = Strategy.OPT_IN)
public class SparkMaxMotor implements Motor {

  private final MotorConfig config;

  @Logged(name = "Leader")
  private final SparkMax spark;

  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;
  private final List<SparkMax> followers = new ArrayList<>();

  private SparkMaxSim sparkSim = null;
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

  @Logged(name = "Connected")
  private boolean connected = true;

  @Logged(name = "Follower Amps")
  private double[] followerAmps;

  public SparkMaxMotor(MotorConfig config) {
    this.config = config;

    spark = new SparkMax(config.canPort, config.id, MotorType.kBrushless);
    encoder = spark.getEncoder();
    controller = spark.getClosedLoopController();

    for (var follower : config.followers) {
      followers.add(new SparkMax(config.canPort, follower.id(), MotorType.kBrushless));
    }
    followerAmps = new double[followers.size()];

    configure(PersistMode.kPersistParameters);
    encoder.setPosition(0.0);

    if (RobotBase.isSimulation()) {
      sparkSim = new SparkMaxSim(spark, DCMotor.getNEO(1));
      sim = new MotorSim(DCMotor.getNEO(1 + followers.size()), config);
    }

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void configure(PersistMode persistMode) {
    var leaderConfig = new SparkMaxConfig();
    leaderConfig
        .inverted(config.inverted)
        .idleMode(config.brake ? IdleMode.kBrake : IdleMode.kCoast)
        .voltageCompensation(12.0)
        .smartCurrentLimit((int) config.currentLimit.in(Amps));
    leaderConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(config.kP, config.kI, config.kD);
    leaderConfig.closedLoop.feedForward.kS(config.kS).kV(config.kV).kA(config.kA).kG(config.kG);

    tryUntilOk(
        spark, 5, () -> spark.configure(leaderConfig, ResetMode.kResetSafeParameters, persistMode));

    for (int i = 0; i < followers.size(); i++) {
      var follower = followers.get(i);
      var followerConfig = new SparkMaxConfig();
      followerConfig
          .follow(spark, config.followers.get(i).opposed())
          .idleMode(config.brake ? IdleMode.kBrake : IdleMode.kCoast)
          .voltageCompensation(12.0)
          .smartCurrentLimit((int) config.currentLimit.in(Amps));

      tryUntilOk(
          follower,
          5,
          () -> follower.configure(followerConfig, ResetMode.kResetSafeParameters, persistMode));
    }
  }

  private void periodic() {
    if (sim != null) {
      double busVolts = RoboRioSim.getVInVoltage();
      sim.update(sparkSim.getAppliedOutput() * busVolts);
      // spark sim wants motor RPM, not mechanism
      sparkSim.iterate(sim.velocityRps() * 60.0 * config.gearRatio, busVolts, MotorSim.DT);
    }

    var position = encoder.getPosition();
    var velocity = encoder.getVelocity();
    connected = position.isValid() && velocity.isValid();
    positionRotations = position.get(0.0) / config.gearRatio;
    velocityRpm = velocity.get(0.0) / config.gearRatio;

    for (int i = 0; i < followers.size(); i++) {
      followerAmps[i] = followers.get(i).getOutputCurrent().get(0.0);
    }
  }

  @Override
  public void setVoltage(Voltage volts) {
    mode = ControlMode.VOLTAGE;
    setpoint = volts.in(Volts);
    spark.setVoltage(setpoint);
  }

  @Override
  public void setVelocity(AngularVelocity velocity) {
    mode = ControlMode.VELOCITY;
    setpoint = velocity.in(RPM);
    controller.setSetpoint(setpoint * config.gearRatio, ControlType.kVelocity);
  }

  @Override
  public void setPosition(Angle position) {
    mode = ControlMode.POSITION;
    setpoint = position.in(Rotations);
    controller.setSetpoint(setpoint * config.gearRatio, ControlType.kPosition);
  }

  @Override
  public void stop() {
    mode = ControlMode.STOPPED;
    setpoint = 0.0;
    spark.stopMotor();
  }

  @Override
  public void resetPosition(Angle position) {
    double motorRotations = position.in(Rotations) * config.gearRatio;
    encoder.setPosition(motorRotations);
    if (sim != null) {
      sparkSim.setPosition(motorRotations);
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
    return Volts.of(spark.getAppliedOutput().get(0.0) * spark.getBusVoltage().get(0.0));
  }

  @Override
  public Current getCurrent() {
    return Amps.of(spark.getOutputCurrent().get(0.0));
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
    return connected && spark.getLastError() == REVLibError.kOk;
  }

  @Override
  public MotorConfig getConfig() {
    return config;
  }

  @Override
  public void applyConfig() {
    // dont burn flash every time a tunable changes
    configure(PersistMode.kNoPersistParameters);
  }
}
