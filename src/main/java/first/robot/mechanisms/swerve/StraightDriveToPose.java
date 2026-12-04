package first.robot.mechanisms.swerve;

import static first.robot.mechanisms.swerve.DriveToPoseConstants.*;

import first.robot.util.tunable.TunableWatchdog;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.TrapezoidProfile;

class StraightDriveToPose {
  private final ProfiledPIDController driveController =
      new ProfiledPIDController(
          DRIVE_KP,
          0.0,
          DRIVE_KD,
          new TrapezoidProfile.Constraints(DRIVE_MAX_VELOCITY, DRIVE_MAX_ACCELERATION));
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          THETA_KP,
          0.0,
          THETA_KD,
          new TrapezoidProfile.Constraints(THETA_MAX_VELOCITY, THETA_MAX_ACCELERATION));

  StraightDriveToPose() {
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    applyTuning();
    TunableWatchdog.watch(
        "Drive to pose",
        () ->
            new double[] {
              DRIVE_KP,
              DRIVE_KD,
              DRIVE_MAX_VELOCITY,
              DRIVE_MAX_ACCELERATION,
              DRIVE_TOLERANCE,
              THETA_KP,
              THETA_KD,
              THETA_MAX_VELOCITY,
              THETA_MAX_ACCELERATION,
              THETA_TOLERANCE
            },
        this::applyTuning);
  }

  private void applyTuning() {
    driveController.setP(DRIVE_KP);
    driveController.setD(DRIVE_KD);
    driveController.setConstraints(
        new TrapezoidProfile.Constraints(DRIVE_MAX_VELOCITY, DRIVE_MAX_ACCELERATION));
    driveController.setTolerance(DRIVE_TOLERANCE);
    thetaController.setP(THETA_KP);
    thetaController.setD(THETA_KD);
    thetaController.setConstraints(
        new TrapezoidProfile.Constraints(THETA_MAX_VELOCITY, THETA_MAX_ACCELERATION));
    thetaController.setTolerance(THETA_TOLERANCE);
  }

  void reset(Pose2d currentPose, Pose2d targetPose) {
    driveController.reset(currentPose.getTranslation().getDistance(targetPose.getTranslation()));
    thetaController.reset(currentPose.getRotation().getRadians());
  }

  ChassisVelocities calculate(Pose2d currentPose, Pose2d targetPose) {
    double currentDistance = currentPose.getTranslation().getDistance(targetPose.getTranslation());
    double driveVelocityScalar = driveController.calculate(currentDistance, 0.0);
    if (driveController.atGoal()) driveVelocityScalar = 0.0;

    double thetaVelocity =
        thetaController.calculate(
            currentPose.getRotation().getRadians(), targetPose.getRotation().getRadians());
    if (thetaController.atGoal()) thetaVelocity = 0.0;

    Rotation2d awayFromTarget =
        currentPose
            .getTranslation()
            .minus(targetPose.getTranslation())
            .getAngle()
            .orElse(Rotation2d.ZERO);
    Translation2d driveVelocity =
        new Pose2d(Translation2d.ZERO, awayFromTarget)
            .transformBy(new Transform2d(driveVelocityScalar, 0.0, Rotation2d.ZERO))
            .getTranslation();
    return new ChassisVelocities(driveVelocity.getX(), driveVelocity.getY(), thetaVelocity);
  }

  boolean atGoal() {
    return driveController.atGoal() && thetaController.atGoal();
  }
}
