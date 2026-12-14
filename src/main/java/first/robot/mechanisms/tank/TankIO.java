package first.robot.mechanisms.tank;

import static first.robot.mechanisms.tank.TankConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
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
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;

public interface TankIO extends StateIO<TankIO.TankIOInputs, TankIO.TankRequest> {
  @AutoLog
  public static class TankIOInputs {
    public boolean connected = false;
    public double leftPositionMeters = 0.0;
    public double rightPositionMeters = 0.0;
    public double leftVelocityMetersPerSec = 0.0;
    public double rightVelocityMetersPerSec = 0.0;
    public double leftAppliedVolts = 0.0;
    public double rightAppliedVolts = 0.0;
    public double currentAmps = 0.0;
    public boolean gyroConnected = false;
    public Rotation2d yaw = Rotation2d.ZERO;
  }

  public record TankRequest(double leftVolts, double rightVolts) {
    public static final TankRequest STOP = new TankRequest(0.0, 0.0);
  }

  class Sim implements TankIO {
    private static final double DT = 0.02;

    private double leftPosition = 0.0;
    private double rightPosition = 0.0;
    private double leftVelocity = 0.0;
    private double rightVelocity = 0.0;
    private double leftVolts = 0.0;
    private double rightVolts = 0.0;
    private double yawRadians = 0.0;

    @Override
    public void updateInputs(TankIOInputs inputs) {
      inputs.connected = true;
      inputs.leftPositionMeters = leftPosition;
      inputs.rightPositionMeters = rightPosition;
      inputs.leftVelocityMetersPerSec = leftVelocity;
      inputs.rightVelocityMetersPerSec = rightVelocity;
      inputs.leftAppliedVolts = leftVolts;
      inputs.rightAppliedVolts = rightVolts;
      inputs.currentAmps = (Math.abs(leftVolts) + Math.abs(rightVolts)) * 4.0;
      inputs.gyroConnected = true;
      inputs.yaw = Rotation2d.fromRadians(yawRadians);
    }

    @Override
    public void applyOutputs(TankRequest request) {
      leftVolts = Math.clamp(request.leftVolts(), -12.0, 12.0);
      rightVolts = Math.clamp(request.rightVolts(), -12.0, 12.0);
      leftVelocity = leftVolts / 12.0 * SIM_MAX_SPEED_METERS_PER_SEC;
      rightVelocity = rightVolts / 12.0 * SIM_MAX_SPEED_METERS_PER_SEC;
      leftPosition += leftVelocity * DT;
      rightPosition += rightVelocity * DT;
      yawRadians += (rightVelocity - leftVelocity) / TRACK_WIDTH_METERS * DT;
    }
  }

  class Real implements TankIO {
    private static final double METERS_PER_MOTOR_ROTATION =
        2.0 * Math.PI * WHEEL_RADIUS_METERS / GEAR_RATIO;

    private final SparkMax left;
    private final SparkMax left2;
    private final SparkMax right;
    private final SparkMax right2;
    private final RelativeEncoder leftEncoder;
    private final RelativeEncoder rightEncoder;
    private final Pigeon2 pigeon = new Pigeon2(Schematic.PIGEON_CAN_ID, Schematic.CAN_BUS);
    private final StatusSignal<Angle> yaw = pigeon.getYaw();

    public Real() {
      left = leader(Schematic.TANK_LEFT_1_CAN_ID, LEFT_INVERTED);
      left2 = follower(Schematic.TANK_LEFT_2_CAN_ID, left, LEFT_MOTOR_2_OPPOSES_MOTOR_1);
      right = leader(Schematic.TANK_RIGHT_1_CAN_ID, RIGHT_INVERTED);
      right2 = follower(Schematic.TANK_RIGHT_2_CAN_ID, right, RIGHT_MOTOR_2_OPPOSES_MOTOR_1);
      leftEncoder = left.getEncoder();
      rightEncoder = right.getEncoder();

      pigeon.getConfigurator().apply(new Pigeon2Configuration());
      pigeon.getConfigurator().setYaw(0.0);
      yaw.setUpdateFrequency(50.0);
      pigeon.optimizeBusUtilization();
    }

    private static SparkMax leader(int canId, boolean inverted) {
      SparkMax motor = new SparkMax(Schematic.CAN_PORT, canId, MotorType.kBrushless);
      var config = new SparkMaxConfig();
      config.inverted(inverted).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT);
      motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      return motor;
    }

    private static SparkMax follower(int canId, SparkMax leader, boolean opposesLeader) {
      SparkMax motor = new SparkMax(Schematic.CAN_PORT, canId, MotorType.kBrushless);
      var config = new SparkMaxConfig();
      config
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(CURRENT_LIMIT)
          .follow(leader, opposesLeader);
      motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      return motor;
    }

    @Override
    public void updateInputs(TankIOInputs inputs) {
      var leftPosition = leftEncoder.getPosition();
      var rightPosition = rightEncoder.getPosition();
      var leftVelocity = leftEncoder.getVelocity();
      var rightVelocity = rightEncoder.getVelocity();
      var leftOutput = left.getAppliedOutput();
      var rightOutput = right.getAppliedOutput();
      var leftBus = left.getBusVoltage();
      var rightBus = right.getBusVoltage();
      var leftCurrent = left.getOutputCurrent();
      var left2Current = left2.getOutputCurrent();
      var rightCurrent = right.getOutputCurrent();
      var right2Current = right2.getOutputCurrent();
      inputs.connected =
          leftPosition.isValid()
              && rightPosition.isValid()
              && leftVelocity.isValid()
              && rightVelocity.isValid()
              && leftOutput.isValid()
              && rightOutput.isValid()
              && leftBus.isValid()
              && rightBus.isValid()
              && leftCurrent.isValid()
              && left2Current.isValid()
              && rightCurrent.isValid()
              && right2Current.isValid();
      inputs.leftPositionMeters = leftPosition.get() * METERS_PER_MOTOR_ROTATION;
      inputs.rightPositionMeters = rightPosition.get() * METERS_PER_MOTOR_ROTATION;
      inputs.leftVelocityMetersPerSec = leftVelocity.get() / 60.0 * METERS_PER_MOTOR_ROTATION;
      inputs.rightVelocityMetersPerSec = rightVelocity.get() / 60.0 * METERS_PER_MOTOR_ROTATION;
      inputs.leftAppliedVolts = leftOutput.get() * leftBus.get();
      inputs.rightAppliedVolts = rightOutput.get() * rightBus.get();
      inputs.currentAmps =
          leftCurrent.get() + left2Current.get() + rightCurrent.get() + right2Current.get();

      inputs.gyroConnected = BaseStatusSignal.refreshAll(yaw).isOK();
      inputs.yaw = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    }

    @Override
    public void applyOutputs(TankRequest request) {
      left.setVoltage(request.leftVolts());
      right.setVoltage(request.rightVolts());
    }
  }
}
