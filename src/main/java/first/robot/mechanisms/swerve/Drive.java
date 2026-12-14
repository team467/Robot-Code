package first.robot.mechanisms.swerve;

import static first.robot.mechanisms.swerve.DriveConstants.MODULE_COUNT;

import com.pathplanner.lib.command3.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.PathPlannerLogging;
import first.robot.Constants;
import first.robot.mechanisms.framework.Ownership;
import first.robot.mechanisms.framework.RequestedState;
import first.robot.util.FieldFrame;
import first.robot.util.tunable.TunableWatchdog;
import java.util.List;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.system.Timer;

public class Drive implements Mechanism, RequestedState {
  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[MODULE_COUNT];

  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(DriveConstants.MODULE_TRANSLATIONS);
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private final SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

  private final PIDController headingController = new PIDController(0.0, 0.0, 0.0);
  private final StraightDriveToPose straightDriveToPose = new StraightDriveToPose();

  private final RobotConfig pathConfig =
      new RobotConfig(
          DriveConstants.ROBOT_MASS_KG,
          DriveConstants.ROBOT_MOI,
          new ModuleConfig(
              DriveConstants.WHEEL_RADIUS_METERS,
              DriveConstants.MAX_SPEED_METERS_PER_SEC,
              DriveConstants.WHEEL_COF,
              DriveConstants.DRIVE_GEARBOX,
              DriveConstants.DRIVE_MOTOR_REDUCTION,
              DriveConstants.DRIVE_MOTOR_CURRENT_LIMIT,
              1),
          DriveConstants.MODULE_TRANSLATIONS);
  private final PPHolonomicDriveController pathController = newPathController();
  private final Timer trajectoryTimer = new Timer();
  private PathPlannerTrajectory trajectory;

  public enum DriveMode {
    DRIVE,
    ALIGN,
    FOLLOW,
    AIM,
    CHARACTERIZE
  }

  private record StateRequest(
      DriveMode mode,
      ChassisVelocities chassisVelocity,
      Pose2d desiredPose,
      PathPlannerPath activePath,
      double characterizationVolts) {}

  private StateRequest requestedState =
      new StateRequest(DriveMode.DRIVE, new ChassisVelocities(), null, null, 0.0);

  private boolean controllerNeedsReset = false;

  private boolean aligned = false;
  private boolean aimed = false;
  private boolean pathFinished = false;

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0);
    modules[1] = new Module(frModuleIO, 1);
    modules[2] = new Module(blModuleIO, 2);
    modules[3] = new Module(brModuleIO, 3);

    OdometryThread.getInstance().start();

    headingController.enableContinuousInput(-Math.PI, Math.PI);
    applyHeadingTuning();
    TunableWatchdog.watch(
        "Heading controller",
        () ->
            new double[] {
              DriveConstants.HEADING_KP,
              DriveConstants.HEADING_KD,
              DriveConstants.HEADING_TOLERANCE_DEG
            },
        this::applyHeadingTuning);

    configurePathPlanner();

    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void applyHeadingTuning() {
    headingController.setPID(DriveConstants.HEADING_KP, 0.0, DriveConstants.HEADING_KD);
    headingController.setTolerance(Units.degreesToRadians(DriveConstants.HEADING_TOLERANCE_DEG));
  }

  private void updateInputs() {
    odometryLock.lock();
    try {
      gyroIO.updateInputs(gyroInputs);
      Logger.processInputs("Drive/Gyro", gyroInputs);
      for (var module : modules) {
        module.periodic();
      }
    } finally {
      odometryLock.unlock();
    }

    double[] sampleTimestamps = modules[0].getOdometryTimestamps();
    int sampleCount = sampleTimestamps.length;
    for (var module : modules) {
      sampleCount = Math.min(sampleCount, module.getOdometryPositions().length);
    }
    for (int i = 0; i < sampleCount; i++) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[MODULE_COUNT];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[MODULE_COUNT];
      for (int moduleIndex = 0; moduleIndex < MODULE_COUNT; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      if (gyroInputs.connected && i < gyroInputs.odometryYawPositions.length) {
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
    }
  }

  private DriveMode loggedMode;

  public void applyOutputs() {
    if (requestedState.mode() != loggedMode) {
      Logger.recordOutput("Drive/Mode", requestedState.mode());
      loggedMode = requestedState.mode();
    }

    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
      stop();
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
      return;
    }

    boolean starting = controllerNeedsReset;
    controllerNeedsReset = false;
    Pose2d pose = getPose();

    switch (requestedState.mode()) {
      case DRIVE -> runVelocity(requestedState.chassisVelocity().toRobotRelative(getRotation()));
      case ALIGN -> {
        Pose2d target = requestedState.desiredPose();
        if (starting) {
          straightDriveToPose.reset(pose, target);
        }
        runVelocity(straightDriveToPose.calculate(pose, target).toRobotRelative(getRotation()));
        aligned = straightDriveToPose.atGoal();
      }
      case FOLLOW -> {
        if (starting) {
          startTrajectory(requestedState.activePath());
        }
        double time = trajectoryTimer.get();
        PathPlannerTrajectoryState setpoint = trajectory.sample(time);
        Logger.recordOutput(
            "Odometry/TrajectorySetpoint", FieldFrame.fromBlueCorner(setpoint.pose));
        runVelocity(
            pathController.calculateRobotRelativeSpeeds(FieldFrame.toBlueCorner(pose), setpoint));
        pathFinished = time >= trajectory.getTotalTimeSeconds();
      }
      case AIM -> {
        if (starting) {
          headingController.reset();
        }
        ChassisVelocities translation = requestedState.chassisVelocity();
        double omega = headingOmega(headingTo(requestedState.desiredPose()));
        runVelocity(
            new ChassisVelocities(translation.vx, translation.vy, omega)
                .toRobotRelative(getRotation()));
        aimed = headingController.atSetpoint();
      }
      case CHARACTERIZE -> {
        for (var module : modules) {
          module.runCharacterization(requestedState.characterizationVolts());
        }
      }
    }
  }

  private void write(StateRequest request) {
    Ownership.check(this);
    boolean newPath = request.mode() == DriveMode.FOLLOW;
    if (newPath || request.mode() != requestedState.mode()) {
      controllerNeedsReset = true;
      aligned = false;
      aimed = false;
      pathFinished = false;
    }
    if (request.desiredPose() != null
        && !request.desiredPose().equals(requestedState.desiredPose())) {
      aligned = false;
      aimed = false;
    }
    requestedState = request;
  }

  public void drive(ChassisVelocities fieldRelative) {
    write(new StateRequest(DriveMode.DRIVE, fieldRelative, null, null, 0.0));
  }

  public void stop() {
    drive(new ChassisVelocities());
  }

  public void alignTo(Pose2d desiredPose) {
    write(new StateRequest(DriveMode.ALIGN, null, desiredPose, null, 0.0));
  }

  public void followPath(PathPlannerPath path) {
    write(new StateRequest(DriveMode.FOLLOW, null, null, path, 0.0));
  }

  public void aim(ChassisVelocities fieldRelative, Pose2d target) {
    write(new StateRequest(DriveMode.AIM, fieldRelative, target, null, 0.0));
  }

  public void characterize(double volts) {
    write(new StateRequest(DriveMode.CHARACTERIZE, null, null, null, volts));
  }

  public DriveMode getMode() {
    return requestedState.mode();
  }

  @Override
  @AutoLogOutput(key = "Drive/AtRequestedState")
  public boolean atRequestedState() {
    return switch (requestedState.mode()) {
      case ALIGN -> aligned;
      case AIM -> aimed;
      case FOLLOW -> pathFinished;
      case DRIVE, CHARACTERIZE -> true;
    };
  }

  @AutoLogOutput(key = "Drive/Aligned")
  public boolean isAligned() {
    return aligned;
  }

  @AutoLogOutput(key = "Drive/Aimed")
  public boolean isAimed() {
    return aimed;
  }

  @AutoLogOutput(key = "Drive/PathFinished")
  public boolean isPathFinished() {
    return pathFinished;
  }

  public PathPlannerTrajectory getTrajectory() {
    return trajectory;
  }

  public double getTrajectoryTime() {
    return trajectoryTimer.get();
  }

  private void startTrajectory(PathPlannerPath path) {
    PathPlannerPath alliancePath =
        isRedAlliance() && !path.preventFlipping ? path.flipPath() : path;
    ChassisVelocities currentVelocities = getChassisVelocities();
    trajectory = alliancePath.generateTrajectory(currentVelocities, getRotation(), pathConfig);
    pathController.reset(FieldFrame.toBlueCorner(getPose()), currentVelocities);
    trajectoryTimer.restart();
    logPath(alliancePath.getPathPoses());
  }

  private static PPHolonomicDriveController newPathController() {
    return new PPHolonomicDriveController(
        new PIDConstants(DriveConstants.PP_TRANSLATION_KP, 0.0, DriveConstants.PP_TRANSLATION_KD),
        new PIDConstants(DriveConstants.PP_ROTATION_KP, 0.0, DriveConstants.PP_ROTATION_KD));
  }

  private void configurePathPlanner() {
    AutoBuilder.configure(
        () -> FieldFrame.toBlueCorner(getPose()),
        pose -> setPose(FieldFrame.fromBlueCorner(pose)),
        this::getChassisVelocities,
        (speeds, feedforwards) -> drive(speeds.toFieldRelative(getRotation())),
        newPathController(),
        pathConfig,
        Drive::isRedAlliance,
        this);

    PathPlannerLogging.setLogActivePathCallback(Drive::logPath);
    PathPlannerLogging.setLogTargetPoseCallback(
        pose ->
            Logger.recordOutput("Odometry/TrajectorySetpoint", FieldFrame.fromBlueCorner(pose)));
  }

  private static void logPath(List<Pose2d> cornerPoses) {
    Logger.recordOutput(
        "Odometry/Trajectory",
        cornerPoses.stream().map(FieldFrame::fromBlueCorner).toArray(Pose2d[]::new));
  }

  private void runVelocity(ChassisVelocities robotRelative) {
    ChassisVelocities discreteSpeeds = robotRelative.discretize(Constants.LOOP_PERIOD_SECONDS);
    SwerveModuleVelocity[] setpointStates =
        SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(discreteSpeeds),
            DriveConstants.MAX_SPEED_METERS_PER_SEC);

    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    SwerveModuleVelocity[] optimizedStates = new SwerveModuleVelocity[MODULE_COUNT];
    for (int i = 0; i < MODULE_COUNT; i++) {
      optimizedStates[i] = modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", optimizedStates);
  }

  private Rotation2d headingTo(Pose2d target) {
    Translation2d offset = target.getTranslation().minus(getPose().getTranslation());
    if (offset.getNorm() < DriveConstants.AIM_MIN_DISTANCE_METERS) {
      return getRotation();
    }
    return new Rotation2d(Math.atan2(offset.getY(), offset.getX()));
  }

  private double headingOmega(Rotation2d heading) {
    return Math.clamp(
        headingController.calculate(getRotation().getRadians(), heading.getRadians()),
        -getMaxAngularSpeedRadPerSec(),
        getMaxAngularSpeedRadPerSec());
  }

  public static boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  @AutoLogOutput(key = "SwerveStates/Measured")
  public SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[MODULE_COUNT];
    for (int i = 0; i < MODULE_COUNT; i++) {
      states[i] = modules[i].getVelocity();
    }
    return states;
  }

  public SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[MODULE_COUNT];
    for (int i = 0; i < MODULE_COUNT; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[MODULE_COUNT];
    for (int i = 0; i < MODULE_COUNT; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < MODULE_COUNT; i++) {
      output += modules[i].getFFCharacterizationVelocity() / MODULE_COUNT;
    }
    return output;
  }

  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  @AutoLogOutput(key = "Drive/Tilted")
  public boolean isTilted() {
    return Math.abs(gyroInputs.roll) > DriveConstants.ROLL_THRESHOLD
        || Math.abs(gyroInputs.pitch) > DriveConstants.PITCH_THRESHOLD;
  }

  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    poseEstimator.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
  }

  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  public double getMaxAngularSpeedRadPerSec() {
    return DriveConstants.MAX_SPEED_METERS_PER_SEC / DriveConstants.DRIVE_BASE_RADIUS;
  }
}
