package first.robot.commands.auto;

import first.robot.mechanisms.swerve.Drive;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.util.Units;

public class RotateToOrientation implements Command {
  private static final double KP = 2.5;
  private static final double KD = 0.01;
  private static final double MAX_VELOCITY = Units.degreesToRadians(360);
  private static final double MAX_ACCELERATION = Units.degreesToRadians(720.0);
  private static final double TOLERANCE = Units.degreesToRadians(1.0);

  private final Drive drive;
  private final Supplier<Rotation2d> headingSupplier;
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(KP, 0, KD, new Constraints(MAX_VELOCITY, MAX_ACCELERATION));

  public RotateToOrientation(Drive drive, Supplier<Rotation2d> headingSupplier) {
    this.drive = drive;
    this.headingSupplier = headingSupplier;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    thetaController.setTolerance(TOLERANCE);
  }

  public static RotateToOrientation facing(Drive drive, Supplier<Translation2d> point) {
    return new RotateToOrientation(
        drive,
        () ->
            point
                .get()
                .minus(drive.getPose().getTranslation())
                .getAngle()
                .orElse(drive.getRotation()));
  }

  @Override
  public void run(Coroutine coroutine) {
    Pose2d currentPose = drive.getPose();
    Rotation2d target = headingSupplier.get();
    Logger.recordOutput("RotateToOrientation/TargetPose", target);
    thetaController.reset(currentPose.getRotation().getRadians());

    while (true) {
      currentPose = drive.getPose();
      target = headingSupplier.get();
      double thetaVelocity =
          thetaController.calculate(currentPose.getRotation().getRadians(), target.getRadians());
      if (thetaController.atGoal()) {
        break;
      }
      drive.drive(new ChassisVelocities(0, 0, thetaVelocity));
      coroutine.yield();
    }
    drive.stop();
  }

  @Override
  public void onCancel() {
    drive.stop();
  }

  @Override
  public String name() {
    return "RotateToOrientation";
  }

  @Override
  public Set<Mechanism> requirements() {
    return Set.of(drive);
  }
}
