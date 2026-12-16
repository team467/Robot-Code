package frc.robot.commands.drive;

import frc.robot.subsystems.swerve.Drive;
import frc.robot.subsystems.swerve.DriveConstants;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities; // Removed or renamed
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

public class DriveCommands {

  private static final double DEADBAND = 0.1;
  private static final double ANGLE_KP = 0.5;
  private static final double ANGLE_KD = 1.0;
  private static final double ANGLE_MAX_VELOCITY = 6.0;
  private static final double ANGLE_MAX_ACCELERATION = 20.0;
  private static final double FF_START_DELAY = 2.0; // Secs
  private static final double FF_RAMP_RATE = 0.75; // Volts/Sec
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // Rad/Sec
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // Rad/Sec^2

  private DriveCommands() {}

  /**
   * Computes the linear velocity of a robot based on joystick inputs
   *
   * @param x The X-axis input from the joystick, representing horizontal movement.
   * @param y The Y-axis input from the joystick, representing vertical movement.
   * @return A Translation2d object representing the linear velocity in the X and Y directions.
   */
  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    // Apply deadband
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));

    // Square magnitude for more precise control
    linearMagnitude = linearMagnitude * linearMagnitude;

    // Return new linear velocity
    return new Pose2d(new Translation2d(), linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.ZERO))
        .getTranslation();
  }

  /**
   * Field relative drive command using two joysticks (controlling linear and angular velocities).
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return drive
        .runRepeatedly(() -> {
          // Get linear velocity
          Translation2d linearVelocity =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

          // Apply rotation deadband
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);

          // Square rotation value for more precise control
          omega = Math.copySign(omega * omega, omega);

          // Convert to field relative speeds & send command
          ChassisVelocities speeds =
              new ChassisVelocities(
                  linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega * drive.getMaxAngularSpeedRadPerSec());
          boolean isFlipped =
              MatchState.getAlliance().isPresent()
                  && MatchState.getAlliance().get() == Alliance.RED;
          drive.runVelocity(
              speeds.toRobotRelative(
                  isFlipped
                      ? drive.getRotation().plus(new Rotation2d(Math.PI))
                      : drive.getRotation()));
        })
        .named("Joystick Drive");
  }

  /**
   * Field relative drive command using joystick for linear control and PID for angular control.
   * Possible use cases include snapping to an angle, aiming at a vision target, or controlling
   * absolute rotation with a joystick.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier) {

    // Create PID controller
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            ANGLE_KP,
            0.0,
            ANGLE_KD,
            new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    // Construct command
    return drive
        .runRepeatedly(() -> {
          angleController.reset(drive.getRotation().getRadians());

          boolean isFlipped =
              MatchState.getAlliance().isPresent()
                  && MatchState.getAlliance().get() == Alliance.RED;
          // Get linear velocity
          Translation2d linearVelocity =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

          // Calculate angular speed
          double omega =
              angleController.calculate(
                  drive.getRotation().getRadians(), rotationSupplier.get().getRadians());

          // Convert to field relative speeds & send command
          ChassisVelocities speeds =
              new ChassisVelocities(
                  -linearVelocity.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  -linearVelocity.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega);
          drive.runVelocity(
              speeds.toRobotRelative(
                  isFlipped
                      ? drive.getRotation().plus(new Rotation2d(Math.PI))
                      : drive.getRotation()));
        })
        .named("Joystick Drive at Angle");
  }

  /**
   * Measures the velocity feedforward constants for the drive motors.
   *
   * <p>This command should only be used in voltage control mode.
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return drive
        .run(coro -> {
          velocitySamples.clear();
          voltageSamples.clear();

          // Change: Originally had a timeout of FF_START_DELAY seconds
          drive.runCharacterization(0.0);

          timer.restart();

          while (true) {
            double voltage = timer.get() * FF_RAMP_RATE;
            drive.runCharacterization(voltage);
            velocitySamples.add(drive.getFFCharacterizationVelocity());
            voltageSamples.add(voltage);
            coro.yield();
          }
        })
        .whenCanceled(() -> {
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

          NumberFormat formatter = new DecimalFormat("#0.00000");
          System.out.println("********** Drive FF Characterization Results **********");
          System.out.println("\tkS: " + formatter.format(kS));
          System.out.println("\tkV: " + formatter.format(kV));
        })
        .named("FF Characterization");
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Command.parallel(
            drive
                .run(coro -> {
                  limiter.reset(0.0);

                  while (true) {
                    double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                    drive.runVelocity(new ChassisVelocities(0.0, 0.0, speed));

                    coro.yield();
                  }
                })
                .named("Drive control sequence"),
            Command.noRequirements(
                    coro -> {
                      coro.wait(org.wpilib.units.Units.Second.of(1));

                      state.positions = drive.getWheelRadiusCharacterizationPositions();
                      state.lastAngle = drive.getRotation();
                      state.gyroDelta = 0.0;

                      while (true) {
                        var rotation = drive.getRotation();
                        state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                        state.lastAngle = rotation;

                        coro.yield();
                      }
                    })
                .whenCanceled(() -> {
                  double[] positions = drive.getWheelRadiusCharacterizationPositions();
                  double wheelDelta = 0.0;
                  for (int i = 0; i < 4; i++) {
                    wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                  }
                  double wheelRadius =
                      (state.gyroDelta * DriveConstants.driveBaseRadius) / wheelDelta;

                  NumberFormat formatter = new DecimalFormat("#0.000");
                  System.out.println("********** Wheel Radius Characterization Results **********");
                  System.out.println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                  System.out.println(
                      "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                  System.out.println(
                      "\tWheel Radius: "
                          + formatter.format(wheelRadius)
                          + " meters, "
                          + formatter.format(Units.metersToInches(wheelRadius))
                          + " inches");
                })
                .named("Measurement sequence"))
        .named("Wheel Radius Characterization");
  }

  private static class WheelRadiusCharacterizationState {

    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.ZERO;
    double gyroDelta = 0.0;
  }
}
