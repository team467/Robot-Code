package first.robot.mechanisms.swerve;

import static first.robot.commands.CommandHelpers.reach;
import static first.robot.commands.CommandHelpers.repeat;

import com.pathplanner.lib.command3.EventScheduler;
import com.pathplanner.lib.path.PathPlannerPath;
import first.robot.commands.CommandHelpers;
import java.text.DecimalFormat;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.POVDirection;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

public class DriveCommands {
  private final Drive drive;

  public DriveCommands(Drive drive) {
    this.drive = drive;
  }

  public Command idle() {
    return drive
        .run(coroutine -> repeat(coroutine, drive::stop))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive.Idle");
  }

  public Command driverControl(CommandGamepad controller) {
    return CommandHelpers.run(
        drive,
        "Drive.DriverControl",
        () -> {
          double omega = MathUtil.applyDeadband(-controller.getRightX(), DriveConstants.DEADBAND);
          omega =
              Math.copySign(Math.pow(Math.abs(omega), DriveConstants.ROTATION_EXPONENT), omega)
                  * DriveConstants.ROTATION_SPEED_SCALE;
          drive.drive(driverVelocity(controller, omega * drive.getMaxAngularSpeedRadPerSec()));
        });
  }

  public Command driveWithDpad(Supplier<POVDirection> pov) {
    return CommandHelpers.run(
        drive,
        "Drive.DriveWithDpad",
        () -> drive.drive(dpadVelocity(pov.get()).toFieldRelative(drive.getRotation())),
        drive::stop);
  }

  public Command aimAssist(CommandGamepad controller, Supplier<Pose2d> targetPose) {
    return CommandHelpers.run(
        drive,
        "Drive.AimAssist",
        () -> drive.aim(driverVelocity(controller, 0.0), targetPose.get()),
        drive::stop);
  }

  public Command driveToPose(Supplier<Pose2d> targetPose) {
    return drive
        .run(
            coroutine -> {
              reach(coroutine, drive, () -> drive.alignTo(targetPose.get()));
              drive.stop();
            })
        .whenCanceled(drive::stop)
        .named("Drive.DriveToPose");
  }

  public Command followPath(String pathName) {
    return drive
        .run(
            coroutine -> {
              Optional<PathPlannerPath> path = loadPath(pathName);
              if (path.isPresent()) {
                follow(coroutine, path.get());
              }
            })
        .whenCanceled(drive::stop)
        .named("Drive.FollowPath[" + pathName + "]");
  }

  public Command followPath(PathPlannerPath path) {
    return drive
        .run(coroutine -> follow(coroutine, path))
        .whenCanceled(drive::stop)
        .named("Drive.FollowPath");
  }

  private void follow(Coroutine coroutine, PathPlannerPath path) {
    drive.followPath(path);
    coroutine.yield();
    coroutine.fork(
        new EventScheduler().eventsCommand(drive.getTrajectory(), drive::getTrajectoryTime));
    coroutine.waitUntil(drive::atRequestedState);
  }

  public Command resetHeading() {
    return Command.noRequirements(
            coroutine -> {
              Rotation2d forward = Drive.isRedAlliance() ? Rotation2d.PI : Rotation2d.ZERO;
              drive.setPose(new Pose2d(drive.getPose().getTranslation(), forward));
            })
        .named("Drive.ResetHeading");
  }

  private static Optional<PathPlannerPath> loadPath(String pathName) {
    try {
      return Optional.of(PathPlannerPath.fromPathFile(pathName));
    } catch (Exception e) {
      DriverStationErrors.reportError(
          "Failed to load PathPlanner path \"" + pathName + "\": " + e.getMessage(),
          e.getStackTrace());
      return Optional.empty();
    }
  }

  private static Translation2d stickVelocity(CommandGamepad controller) {
    double x = -controller.getLeftY();
    double y = -controller.getLeftX();
    double magnitude = MathUtil.applyDeadband(Math.hypot(x, y), DriveConstants.DEADBAND);
    if (magnitude == 0.0) {
      return Translation2d.ZERO;
    }
    double shaped = Math.min(Math.pow(magnitude, DriveConstants.TRANSLATION_EXPONENT), 1.0);
    double scale = shaped * DriveConstants.TRANSLATION_SPEED_SCALE / Math.hypot(x, y);
    return new Translation2d(x * scale, y * scale).times(DriveConstants.MAX_SPEED_METERS_PER_SEC);
  }

  private static ChassisVelocities driverVelocity(CommandGamepad controller, double omega) {
    Translation2d linear = stickVelocity(controller);
    double sign = Drive.isRedAlliance() ? -1.0 : 1.0;
    return new ChassisVelocities(sign * linear.getX(), sign * linear.getY(), omega);
  }

  private static ChassisVelocities dpadVelocity(POVDirection direction) {
    double speed = DriveConstants.DPAD_SPEED_METERS_PER_SEC;
    double diagonal = speed / Math.sqrt(2.0);
    return switch (direction) {
      case UP -> new ChassisVelocities(speed, 0.0, 0.0);
      case DOWN -> new ChassisVelocities(-speed, 0.0, 0.0);
      case LEFT -> new ChassisVelocities(0.0, speed, 0.0);
      case RIGHT -> new ChassisVelocities(0.0, -speed, 0.0);
      case UP_LEFT -> new ChassisVelocities(diagonal, diagonal, 0.0);
      case UP_RIGHT -> new ChassisVelocities(diagonal, -diagonal, 0.0);
      case DOWN_LEFT -> new ChassisVelocities(-diagonal, diagonal, 0.0);
      case DOWN_RIGHT -> new ChassisVelocities(-diagonal, -diagonal, 0.0);
      case CENTER -> new ChassisVelocities();
    };
  }

  public Command feedforwardCharacterization() {
    List<Double> velocitySamples = new ArrayList<>();
    List<Double> voltageSamples = new ArrayList<>();
    return drive
        .run(
            coroutine -> {
              velocitySamples.clear();
              voltageSamples.clear();

              Timer timer = new Timer();
              timer.start();
              while (timer.get() < DriveConstants.FF_START_DELAY) {
                drive.characterize(0.0);
                coroutine.yield();
              }

              timer.reset();
              while (true) {
                double voltage = timer.get() * DriveConstants.FF_RAMP_RATE;
                drive.characterize(voltage);
                velocitySamples.add(drive.getFFCharacterizationVelocity());
                voltageSamples.add(voltage);
                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              drive.stop();
              int n = velocitySamples.size();
              double sumX = 0.0;
              double sumY = 0.0;
              double sumXY = 0.0;
              double sumX2 = 0.0;
              for (int i = 0; i < n; i++) {
                sumX += velocitySamples.get(i);
                sumY += voltageSamples.get(i);
                sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
              }
              double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
              double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

              var formatter = new DecimalFormat("#0.00000");
              System.out.println("********** Drive FF Characterization Results **********");
              System.out.println("\tkS: " + formatter.format(kS));
              System.out.println("\tkV: " + formatter.format(kV));
            })
        .named("Drive.FeedforwardCharacterization");
  }

  public Command wheelRadiusCharacterization() {
    SlewRateLimiter limiter = new SlewRateLimiter(DriveConstants.WHEEL_RADIUS_RAMP_RATE);
    double[] startPositions = new double[DriveConstants.MODULE_COUNT];
    double[] gyroDelta = new double[1];
    return drive
        .run(
            coroutine -> {
              limiter.reset(0.0);
              Timer timer = new Timer();
              timer.start();
              boolean measuring = false;
              Rotation2d lastAngle = drive.getRotation();
              while (true) {
                double speed = limiter.calculate(DriveConstants.WHEEL_RADIUS_MAX_VELOCITY);
                drive.drive(new ChassisVelocities(0.0, 0.0, speed));

                if (!measuring && timer.get() >= 1.0) {
                  measuring = true;
                  System.arraycopy(
                      drive.getWheelRadiusCharacterizationPositions(),
                      0,
                      startPositions,
                      0,
                      DriveConstants.MODULE_COUNT);
                  lastAngle = drive.getRotation();
                  gyroDelta[0] = 0.0;
                } else if (measuring) {
                  Rotation2d rotation = drive.getRotation();
                  gyroDelta[0] += Math.abs(rotation.minus(lastAngle).getRadians());
                  lastAngle = rotation;
                }
                coroutine.yield();
              }
            })
        .whenCanceled(
            () -> {
              drive.stop();
              double[] positions = drive.getWheelRadiusCharacterizationPositions();
              double wheelDelta = 0.0;
              for (int i = 0; i < DriveConstants.MODULE_COUNT; i++) {
                wheelDelta +=
                    Math.abs(positions[i] - startPositions[i]) / DriveConstants.MODULE_COUNT;
              }
              double wheelRadius = (gyroDelta[0] * DriveConstants.DRIVE_BASE_RADIUS) / wheelDelta;

              var formatter = new DecimalFormat("#0.000");
              System.out.println("********** Wheel Radius Characterization Results **********");
              System.out.println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
              System.out.println("\tGyro Delta: " + formatter.format(gyroDelta[0]) + " radians");
              System.out.println(
                  "\tWheel Radius: "
                      + formatter.format(wheelRadius)
                      + " meters, "
                      + formatter.format(Units.metersToInches(wheelRadius))
                      + " inches");
            })
        .named("Drive.WheelRadiusCharacterization");
  }
}
