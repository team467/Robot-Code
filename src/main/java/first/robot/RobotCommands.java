package first.robot;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import com.pathplanner.lib.path.PathPlannerPath;
import first.robot.commands.auto.RotateToOrientation;
import first.robot.mechanisms.framework.RequestedState;
import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.intake.IntakeConstants;
import first.robot.mechanisms.magiccarpet.MagicCarpet;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.shooter.ShooterConstants;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.DriveConstants;
import first.robot.util.ShotTargeting;
import first.robot.util.ShotTargeting.ZoneId;
import java.text.DecimalFormat;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.ParallelGroupBuilder;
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
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;

public class RobotCommands {
  public enum SysIdDirection {
    FORWARD,
    REVERSE
  }

  private static final double SYSID_RAMP_RATE = 1.0;
  private static final double SYSID_STEP_VOLTAGE = 7.0;
  private static final double SYSID_SETTLE_SECONDS = 1.0;
  private static final double SYSID_TIMEOUT = 10.0;

  private final Drive drive;
  private final Shooter shooter;
  private final MagicCarpet magicCarpet;
  private final Indexer indexer;
  private final Intake intake;
  private final ShotTargeting targeting;

  public RobotCommands(
      Drive drive, MagicCarpet magicCarpet, Shooter shooter, Indexer indexer, Intake intake) {
    this.drive = drive;
    this.magicCarpet = magicCarpet;
    this.shooter = shooter;
    this.indexer = indexer;
    this.intake = intake;
    this.targeting = new ShotTargeting(drive, shooter);
  }

  public void requestIdleStates() {
    drive.stop();
    indexer.stop();
    magicCarpet.stop();
    shooter.stop();
    intake.stopRollers();
    holdIntakeExtend();
  }

  public Command owningMechanisms(String name, Consumer<Coroutine> body) {
    return Command.requiring(drive, intake, shooter, indexer).executing(body).named(name);
  }

  private static void repeat(Coroutine coroutine, Runnable action) {
    while (true) {
      action.run();
      coroutine.yield();
    }
  }

  private static void reach(Coroutine coroutine, RequestedState mechanism, Runnable request) {
    do {
      request.run();
      coroutine.yield();
    } while (!mechanism.atRequestedState());
  }

  private static boolean reach(
      Coroutine coroutine, RequestedState mechanism, Runnable request, Time timeout) {
    Timer timer = new Timer();
    timer.start();
    do {
      request.run();
      coroutine.yield();
    } while (!mechanism.atRequestedState() && !timer.hasElapsed(timeout.in(Seconds)));
    return mechanism.atRequestedState();
  }

  private static void warnTimedOut(String what) {
    DriverStationErrors.reportWarning(what + " gave up waiting", false);
  }

  private static void reachOnce(Coroutine coroutine, RequestedState mechanism, Runnable request) {
    request.run();
    coroutine.waitUntil(mechanism::atRequestedState);
  }

  public Command driveIdle() {
    return drive
        .run(coroutine -> repeat(coroutine, drive::stop))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive.Idle");
  }

  public Command driverControl(CommandGamepad controller) {
    return drive
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      double omega =
                          MathUtil.applyDeadband(-controller.getRightX(), DriveConstants.DEADBAND);
                      omega = Math.copySign(omega * omega, omega);
                      drive.drive(
                          driverVelocity(controller, omega * drive.getMaxAngularSpeedRadPerSec()));
                    }))
        .named("Drive.DriverControl");
  }

  public Command driveWithDpad(Supplier<POVDirection> pov) {
    return drive
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () ->
                        drive.drive(dpadVelocity(pov.get()).toFieldRelative(drive.getRotation()))))
        .whenCanceled(drive::stop)
        .named("Drive.DriveWithDpad");
  }

  public Command aimAssist(CommandGamepad controller, Supplier<Pose2d> targetPose) {
    return drive
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> drive.aim(driverVelocity(controller, 0.0), headingTo(targetPose.get()))))
        .whenCanceled(drive::stop)
        .named("Drive.AimAssist");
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

  public Command driveToHub() {
    return driveToPose(targeting::hubApproachPose);
  }

  public Command aimToHub() {
    return driveToPose(
        () -> new Pose2d(drive.getPose().getTranslation(), targeting.headingToHub()));
  }

  public Command followPath(String pathName) {
    return drive
        .run(
            coroutine -> {
              Optional<PathPlannerPath> path = loadPath(pathName);
              if (path.isEmpty()) {
                return;
              }
              reachOnce(coroutine, drive, () -> drive.followPath(path.get()));
            })
        .whenCanceled(drive::stop)
        .named("Drive.FollowPath[" + pathName + "]");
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

  private Rotation2d headingTo(Pose2d target) {
    Pose2d robot = drive.getPose();
    return new Rotation2d(Math.atan2(target.getY() - robot.getY(), target.getX() - robot.getX()));
  }

  private static Translation2d stickVelocity(CommandGamepad controller) {
    double x = -controller.getLeftY();
    double y = -controller.getLeftX();
    double magnitude = MathUtil.applyDeadband(Math.hypot(x, y), DriveConstants.DEADBAND);
    if (magnitude == 0.0) {
      return Translation2d.ZERO;
    }
    double scale = Math.min(magnitude * magnitude, 1.0) / Math.hypot(x, y);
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

  public Supplier<Distance> hubDistance() {
    return targeting.hubDistance();
  }

  public Command zoneBasedAim() {
    return Command.noRequirements(
            coroutine -> {
              ZoneId zone = targeting.getCurrentZone();
              Optional<Translation2d> target = targeting.zoneTarget(zone);
              if (zone == ZoneId.ZONE_1) {
                coroutine.await(aimToHub());
              } else if (target.isPresent()) {
                coroutine.await(RotateToOrientation.facing(drive, target::get));
              }
            })
        .named("Robot.ZoneBasedAim");
  }

  public Command zoneBasedShooter() {
    return Command.noRequirements(
            coroutine -> {
              ZoneId zone = targeting.getCurrentZone();
              Optional<Translation2d> target = targeting.zoneTarget(zone);
              if (zone == ZoneId.ZONE_1) {
                coroutine.await(spinUpShooterDistance(hubDistance()));
              } else if (target.isPresent()) {
                coroutine.await(spinUpShooterDistance(targeting.robotDistanceTo(target.get())));
              }
            })
        .named("Robot.ZoneBasedShooter");
  }

  private boolean shooterSpinning() {
    return shooter.getSetpoint().gt(RadiansPerSecond.of(0));
  }

  public Command feedUp() {
    return Command.noRequirements(
            coroutine -> {
              coroutine.waitUntil(
                  shooter::isReadyToShoot, Seconds.of(ShooterConstants.FEED_SPINUP_TIMEOUT));
              if (shooterSpinning()) {
                coroutine.await(
                    runIndexer().until(() -> !shooterSpinning()).named("Robot.FeedUp.Run"));
              }
            })
        .named("Robot.FeedUp");
  }

  public Command shoot() {
    return Command.noRequirements(
            coroutine -> {
              coroutine.waitUntil(this::shooterSpinning);
              coroutine.await(
                  new ParallelGroupBuilder()
                      .requiring(feedUp())
                      .optional(slowlyBringInThenShake())
                      .named("Robot.Shoot.FeedAndCollapse"));
            })
        .named("Robot.Shoot");
  }

  public Command stopShootingAuto() {
    return Command.parallel(stopIndexer(), stopShooter()).named("Robot.StopShooting");
  }

  public Command indexerIdle() {
    return indexer
        .run(
            coroutine -> {
              indexer.stop();
              coroutine.park();
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Indexer.Idle");
  }

  public Command runIndexer() {
    return indexer.run(coroutine -> repeat(coroutine, indexer::feed)).named("Indexer.Run");
  }

  public Command reverseIndexer() {
    return indexer.run(coroutine -> repeat(coroutine, indexer::reverse)).named("Indexer.Reverse");
  }

  public Command stopIndexer() {
    return indexer
        .run(
            coroutine -> {
              indexer.stop();
              coroutine.park();
            })
        .named("Indexer.Stop");
  }

  public Command runMagicCarpetWhile(BooleanSupplier shouldRun) {
    return magicCarpet
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      if (shouldRun.getAsBoolean()) {
                        magicCarpet.runBelt();
                      } else {
                        magicCarpet.stop();
                      }
                    }))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("MagicCarpet.RunWhile");
  }

  public Command shooterIdle() {
    return shooter
        .run(
            coroutine -> {
              shooter.stop();
              coroutine.park();
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Shooter.Idle");
  }

  public Command stopShooter() {
    return shooter.run(coroutine -> shooter.stop()).named("Shooter.Stop");
  }

  public Command setShooterVoltage(DoubleSupplier volts) {
    return shooter
        .run(coroutine -> repeat(coroutine, () -> shooter.setVoltage(volts.getAsDouble())))
        .named("Shooter.SetVoltage");
  }

  public Command setShooterVelocity(Supplier<AngularVelocity> velocity) {
    return shooter
        .run(coroutine -> repeat(coroutine, () -> shooter.setTargetVelocity(velocity.get())))
        .named("Shooter.SetVelocity");
  }

  public Command spinUpShooter(double velocityRpm) {
    return setShooterVelocity(() -> RPM.of(velocityRpm));
  }

  public Command spinUpShooterHub() {
    return setShooterVelocity(() -> RPM.of(ShooterConstants.CLOSE_HUB_SHOOTER_RPM));
  }

  public Command spinUpShooterDistance(Supplier<Distance> targetDistance) {
    return setShooterVelocity(shooter.calculateSetpoint(targetDistance));
  }

  public Command shooterSysIdQuasistatic(SysIdDirection direction) {
    boolean forward = direction == SysIdDirection.FORWARD;
    double sign = forward ? 1.0 : -1.0;
    return shooterSysIdTest(
        "Shooter.SysIdQuasistatic",
        forward
            ? SysIdRoutineLog.State.QUASISTATIC_FORWARD
            : SysIdRoutineLog.State.QUASISTATIC_REVERSE,
        time -> sign * SYSID_RAMP_RATE * time);
  }

  public Command shooterSysIdDynamic(SysIdDirection direction) {
    boolean forward = direction == SysIdDirection.FORWARD;
    double sign = forward ? 1.0 : -1.0;
    return shooterSysIdTest(
        "Shooter.SysIdDynamic",
        forward ? SysIdRoutineLog.State.DYNAMIC_FORWARD : SysIdRoutineLog.State.DYNAMIC_REVERSE,
        time -> sign * SYSID_STEP_VOLTAGE);
  }

  private Command shooterSysIdTest(
      String name, SysIdRoutineLog.State state, DoubleUnaryOperator voltage) {
    return shooter
        .run(
            coroutine -> {
              shooter.setVoltage(0.0);
              coroutine.wait(Seconds.of(SYSID_SETTLE_SECONDS));

              Timer timer = new Timer();
              timer.start();
              try {
                while (timer.get() < SYSID_TIMEOUT) {
                  shooter.setVoltage(voltage.applyAsDouble(timer.get()));
                  Logger.recordOutput("Shooter/SysIdState", state.toString());
                  coroutine.yield();
                }
              } finally {
                Logger.recordOutput("Shooter/SysIdState", SysIdRoutineLog.State.NONE.toString());
                shooter.setVoltage(0.0);
              }
            })
        .named(name);
  }

  private void holdIntakeExtend() {
    if (intake.isExtendInVoltageMode()) {
      intake.stopExtend();
    }
  }

  private void shakeIntakeForever(Coroutine coroutine, double center, double offset) {
    double target = center + offset;
    while (true) {
      intake.setExtendPosition(target);
      final double currentTarget = target;
      coroutine.waitUntil(
          () -> intake.atPosition(currentTarget, offset / 2.0),
          Seconds.of(IntakeConstants.SHAKE_SWING_TIMEOUT));
      target = target > center ? center - offset : center + offset;
    }
  }

  private boolean slowCollapseIntake(Coroutine coroutine) {
    BooleanSupplier collapsed =
        () -> intake.atPosition(IntakeConstants.COLLAPSE_POS, IntakeConstants.SAFETY_TOLERANCE);
    intake.setExtendVolts(IntakeConstants.SLOW_VOLTS);
    coroutine.waitUntil(collapsed, Seconds.of(IntakeConstants.SLOW_COLLAPSE_TIMEOUT));
    return collapsed.getAsBoolean();
  }

  public Command intakeIdle() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              holdIntakeExtend();
              coroutine.park();
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  private Command moveIntake(String name, DoubleSupplier position) {
    return intake
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      intake.stopRollers();
                      intake.setExtendPosition(position.getAsDouble());
                    }))
        .named(name);
  }

  public Command extendIntake() {
    return moveIntake("Intake.Extend", () -> IntakeConstants.EXTEND_POS);
  }

  public Command stow() {
    return moveIntake("Intake.Stow", () -> IntakeConstants.COLLAPSE_POS);
  }

  public Command extendToAngleAndIntake(DoubleSupplier position) {
    return intake
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      intake.setExtendPosition(position.getAsDouble());
                      intake.runRollers();
                    }))
        .named("Intake.ExtendToAngleAndIntake");
  }

  public Command extendAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.EXTEND_POS);
  }

  public Command funnelAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.FUNNEL_POS);
  }

  public Command collapseAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.COLLAPSE_POS);
  }

  public Command runRollers() {
    return intake
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      holdIntakeExtend();
                      intake.runRollers();
                    }))
        .named("Intake.RunRollers");
  }

  public Command outtakeRollers() {
    return intake
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      holdIntakeExtend();
                      intake.outtakeRollers();
                    }))
        .named("Intake.OuttakeRollers");
  }

  public Command stopRollers() {
    return intake
        .run(
            coroutine -> {
              holdIntakeExtend();
              intake.stopRollers();
              coroutine.park();
            })
        .named("Intake.StopRollers");
  }

  private Command slowlyBringIn(String name, Runnable rollers, Consumer<Coroutine> afterCollapse) {
    return intake
        .run(
            coroutine -> {
              rollers.run();
              if (slowCollapseIntake(coroutine)) {
                afterCollapse.accept(coroutine);
              } else {
                intake.stopExtend();
                warnTimedOut(name);
                coroutine.park();
              }
            })
        .whenCanceled(intake::stopExtend)
        .named(name);
  }

  private void holdCollapsed(Coroutine coroutine) {
    intake.setExtendPosition(IntakeConstants.COLLAPSE_POS);
    coroutine.park();
  }

  public Command slowlyBringInIntake() {
    return slowlyBringIn("Intake.SlowlyBringIn", intake::runRollers, this::holdCollapsed);
  }

  public Command slowlyBringInIntakeWithoutRollers() {
    return slowlyBringIn(
        "Intake.SlowlyBringInWithoutRollers", intake::stopRollers, this::holdCollapsed);
  }

  public Command slowlyBringInThenShake() {
    return slowlyBringIn(
        "Intake.SlowlyBringInThenShake",
        intake::runRollers,
        coroutine ->
            shakeIntakeForever(
                coroutine,
                IntakeConstants.COLLAPSE_POS - IntakeConstants.SHAKE_POS_OFFSET,
                IntakeConstants.SHAKE_POS_OFFSET));
  }

  public Command runIntakeExtendVolts(DoubleSupplier volts) {
    return intake
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      intake.stopRollers();
                      intake.setExtendVolts(volts.getAsDouble());
                    }))
        .whenCanceled(intake::stopExtend)
        .named("Intake.RunExtendVolts");
  }

  public Command stopExtend() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              intake.stopExtend();
              coroutine.park();
            })
        .named("Intake.StopExtend");
  }

  public Command resetExtendPosition() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              holdIntakeExtend();
              intake.resetExtendPosition();
            })
        .named("Intake.ResetExtend");
  }
}
