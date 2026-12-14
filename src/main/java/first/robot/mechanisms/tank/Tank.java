package first.robot.mechanisms.tank;

import first.robot.commands.CommandHelpers;
import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.swerve.DriveConstants;
import first.robot.mechanisms.tank.TankIO.TankRequest;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.math.estimator.DifferentialDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;

public class Tank extends StateMechanism<TankIOInputsAutoLogged, TankRequest> {
  private final DifferentialDrivePoseEstimator poseEstimator =
      new DifferentialDrivePoseEstimator(Rotation2d.ZERO, 0.0, 0.0, Pose2d.ZERO);
  private Rotation2d heading = Rotation2d.ZERO;
  private double lastLeftMeters = 0.0;
  private double lastRightMeters = 0.0;

  public Tank(TankIO io) {
    super("Tank", io, new TankIOInputsAutoLogged(), TankRequest.STOP);
  }

  @Override
  protected void periodic() {
    if (inputs.gyroConnected) {
      heading = inputs.yaw;
    } else {
      double leftDelta = inputs.leftPositionMeters - lastLeftMeters;
      double rightDelta = inputs.rightPositionMeters - lastRightMeters;
      heading =
          heading.plus(
              Rotation2d.fromRadians((rightDelta - leftDelta) / TankConstants.TRACK_WIDTH_METERS));
    }
    lastLeftMeters = inputs.leftPositionMeters;
    lastRightMeters = inputs.rightPositionMeters;
    poseEstimator.update(heading, inputs.leftPositionMeters, inputs.rightPositionMeters);
    Logger.recordOutput("Tank/Pose", getPose());
  }

  public void arcade(double forward, double turn) {
    double left = forward - turn;
    double right = forward + turn;
    double largest = Math.max(1.0, Math.max(Math.abs(left), Math.abs(right)));
    write(
        new TankRequest(
            left / largest * TankConstants.MAX_VOLTS, right / largest * TankConstants.MAX_VOLTS));
  }

  public void stop() {
    write(TankRequest.STOP);
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(
        heading, inputs.leftPositionMeters, inputs.rightPositionMeters, pose);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  public static class Commands {
    private final Tank tank;

    public Commands(Tank tank) {
      this.tank = tank;
    }

    public Command idle() {
      return tank.run(
              coroutine -> {
                tank.stop();
                coroutine.park();
              })
          .withPriority(Command.LOWEST_PRIORITY)
          .named("Tank.Idle");
    }

    public Command driverControl(CommandGamepad controller) {
      return CommandHelpers.run(
          tank,
          "Tank.DriverControl",
          () ->
              tank.arcade(
                  shape(
                      -controller.getLeftY(),
                      DriveConstants.TRANSLATION_EXPONENT,
                      DriveConstants.TRANSLATION_SPEED_SCALE),
                  shape(
                      -controller.getRightX(),
                      DriveConstants.ROTATION_EXPONENT,
                      DriveConstants.ROTATION_SPEED_SCALE)),
          tank::stop);
    }

    private static double shape(double stick, double exponent, double scale) {
      double cleaned = MathUtil.applyDeadband(stick, DriveConstants.DEADBAND);
      return Math.copySign(Math.pow(Math.abs(cleaned), exponent), cleaned) * scale;
    }
  }
}
