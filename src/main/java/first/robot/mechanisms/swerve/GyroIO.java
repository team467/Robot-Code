package first.robot.mechanisms.swerve;

import static first.robot.Schematic.*;
import static first.robot.mechanisms.swerve.DriveConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import java.util.Queue;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;

public interface GyroIO {
  @AutoLog
  public static class GyroIOInputs {
    public boolean connected = false;
    public Rotation2d yawPosition = Rotation2d.ZERO;
    public double yawVelocityRadPerSec = 0.0;
    public double[] odometryYawTimestamps = new double[] {};
    public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
    public double roll;
    public double pitch;
  }

  public default void updateInputs(GyroIOInputs inputs) {}

  class Real implements GyroIO {
    private final Pigeon2 pigeon = new Pigeon2(PIGEON_CAN_ID, CAN_BUS);
    private final StatusSignal<Angle> yaw = pigeon.getYaw();
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;
    private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();
    private final StatusSignal<LinearAcceleration> accelX = pigeon.getAccelerationX();
    private final StatusSignal<LinearAcceleration> accelY = pigeon.getAccelerationY();
    private final StatusSignal<Angle> robotPitch = pigeon.getPitch();
    private final StatusSignal<Angle> robotRoll = pigeon.getRoll();

    public Real() {
      pigeon.getConfigurator().apply(new Pigeon2Configuration());
      pigeon.getConfigurator().setYaw(0.0);
      yaw.setUpdateFrequency(ODOMETRY_FREQUENCY);
      BaseStatusSignal.setUpdateFrequencyForAll(
          50.0, yawVelocity, accelY, accelX, robotPitch, robotRoll);
      pigeon.optimizeBusUtilization();
      yawTimestampQueue = OdometryThread.getInstance().makeTimestampQueue();
      yawPositionQueue = OdometryThread.getInstance().registerSignal(yaw);
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
      inputs.connected =
          BaseStatusSignal.refreshAll(yaw, yawVelocity, accelX, accelY, robotRoll, robotPitch)
              .isOK();
      inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
      inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
      inputs.odometryYawTimestamps =
          yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
      inputs.odometryYawPositions =
          yawPositionQueue.stream()
              .map((Double value) -> Rotation2d.fromDegrees(value))
              .toArray(Rotation2d[]::new);
      inputs.roll = robotRoll.getValueAsDouble();
      inputs.pitch = robotPitch.getValueAsDouble();

      yawTimestampQueue.clear();
      yawPositionQueue.clear();
    }
  }
}
