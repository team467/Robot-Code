// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static frc.robot.subsystems.shooter.ShooterConstants.CLOSE_HUB_SHOOTER_RPM;
import static org.wpilib.math.util.Units.inchesToMeters;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import frc.lib.utils.AllianceFlipUtil;
import frc.lib.utils.Tunable;
import frc.lib.utils.TunableWatcher;
import frc.robot.FieldConstants.Hub;
import frc.robot.commands.auto.Autos;
import frc.robot.commands.auto.DriveToPose;
import frc.robot.commands.auto.RotateToOrientation;
import frc.robot.commands.drive.DriveCommands;
import frc.robot.opmodes.AutoOpMode;
import frc.robot.subsystems.indexer.Indexer;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.leds.Leds;
import frc.robot.subsystems.magicCarpet.MagicCarpet;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.subsystems.swerve.Drive;
import frc.robot.subsystems.swerve.GyroIO;
import frc.robot.subsystems.swerve.GyroIOPigeon2;
import frc.robot.subsystems.swerve.ModuleIOSim;
import frc.robot.subsystems.swerve.ModuleIOTalonSpark;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.Zone;
import frc.robot.util.Zone.Tuple2d;
import io.github.classgraph.ClassGraph;
import io.github.classgraph.ClassInfo;
import io.github.classgraph.ScanResult;
import java.io.IOException;
import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
@Logged
public class Robot extends OpModeRobot {

  private static final double canErrorTimeThreshold = 0.5; // Seconds to disable alert
  private final Pose2d BBumpClosePose =
      new Pose2d(4.415811061859131, 5.599213600158691, new Rotation2d());
  private final Pose2d BBumpFarPose =
      new Pose2d(11.334761619567871, 5.599213600158691, new Rotation2d());
  private final double FRONT_HUB_OFFSET = inchesToMeters(58.0);
  private final Timer canInitialErrorTimer = new Timer();
  private final Timer canErrorTimer = new Timer();
  private final Alert canErrorAlert =
      new Alert("Init Alerts", "CAN errors detected, robot may not be controllable.", Level.HIGH);
  private final Alert lowBatteryAlert =
      new Alert(
          "Init Alerts",
          "Battery voltage is very low, consider turning off the robot or replacing the battery.",
          Level.MEDIUM);
  // Controller
  private final CommandGamepad driverController = new CommandGamepad(0);
  private final Zone zone1;
  private final Zone zone2;
  private final Zone zone3;
  private final Zone zone4;
  // Subsystems
  private Intake intake = null;
  private Drive drive;
  private Vision vision;
  private Leds leds;
  private MagicCarpet magicCarpet;
  private Indexer indexer;
  private Shooter shooter = null;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    setupTunables();

    if (Constants.getMode() == Constants.Mode.REAL) {
      ProcessBuilder builder = new ProcessBuilder();
      builder.command("sudo", "mount", "/dev/sda1", "/media/sda1");
      try {
        builder.start();
      } catch (IOException e) {
        DriverStationErrors.reportWarning("USB has not been mounted!", e.getStackTrace());
      }
    }

    // Record metadata
    Logger.recordMetadata("Robot", Constants.getRobot().toString());
    Logger.recordMetadata("TuningMode", Boolean.toString(Constants.tuningMode));
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    switch (BuildConstants.DIRTY) {
      case 0 -> Logger.recordMetadata("GitDirty", "All changes committed");
      case 1 -> Logger.recordMetadata("GitDirty", "Uncomitted changes");
      default -> Logger.recordMetadata("GitDirty", "Unknown");
    }

    // Set up data receivers & replay source
    switch (Constants.getMode()) {
      // Running on a real robot, log to a USB stick if possible
      case REAL -> {
        Logger.addDataReceiver(new NT4Publisher());
        String folder = Constants.logFolders.get(Constants.getRobot());
        if (folder != null) {
          Logger.addDataReceiver(new WPILOGWriter(folder));
        }
      }

      // Running a physics simulator, log to NT
      case SIM -> {
        Logger.addDataReceiver(new NT4Publisher());
      }

      // Replaying a log, set up replay source
      case REPLAY -> {
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    // Start AdvantageKit logger
    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.start();

    // Reset alert timers
    canInitialErrorTimer.restart();
    canErrorTimer.restart();

    // Instantiate active subsystems
    if (Constants.getMode() != Constants.Mode.REPLAY) {
      switch (Constants.getRobot()) {
        case ROBOT_2026_COMP -> {
          drive =
              new Drive(
                  new GyroIOPigeon2(),
                  new ModuleIOTalonSpark(0),
                  new ModuleIOTalonSpark(1),
                  new ModuleIOTalonSpark(2),
                  new ModuleIOTalonSpark(3));
          vision = new Vision(drive::addVisionMeasurement);
          leds = new Leds();
          shooter = new Shooter();
          magicCarpet = new MagicCarpet();
          indexer = new Indexer();
          intake = new Intake();

          shooter.setDefaultCommand(shooter.stop());
          magicCarpet.setDefaultCommand(magicCarpet.stop());
          indexer.setDefaultCommand(indexer.stop());
          intake.setDefaultCommand(intake.stop());
        }

        case ROBOT_SIMBOT -> {
          shooter = new Shooter();
          drive =
              new Drive(
                  new GyroIO() {},
                  new ModuleIOSim(),
                  new ModuleIOSim(),
                  new ModuleIOSim(),
                  new ModuleIOSim());
          vision = new Vision(drive::addVisionMeasurement);
          leds = new Leds();
          magicCarpet = new MagicCarpet();
          intake = new Intake();
          indexer = new Indexer();
        }

        case ROBOT_BRIEFCASE -> {}
      }
    }

    zone1 = new Zone(drive::getPose);
    zone2 = new Zone(drive::getPose);
    zone3 = new Zone(drive::getPose);
    zone4 = new Zone(drive::getPose);
    zone1.initializeZone(new Tuple2d(0.0, 0.0), new Tuple2d(3.993527889251709, 8.100430488586426));
    zone2.initializeZone(
        new Tuple2d(4.307533264160156, 8.04629135131836), new Tuple2d(11.9086332321167, 0));
    zone3.initializeZone(
        new Tuple2d(13.69521713256836, 4.061668872833252),
        new Tuple2d(16.51043891906738, 8.078774452209473));
    zone4.initializeZone(
        new Tuple2d(13.69521713256836, 4.061668872833252), new Tuple2d(16.564579010009766, 0));
    Autos autos = new Autos(this);
    //    AutoBuilder.configure(
    //        drive::getPose,
    //        drive::setPose,
    //        drive::getChassisVelocities,
    //        drive::runVelocity,
    //        new PPHolonomicDriveController(new PIDConstants(14.0, 0, 0), new PIDConstants(7, 0,
    // 0)),
    //        ppConfig,
    //        () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED
    //    );
    //    Pathfinding.setPathfinder(new LocalADStarAK());
    //    PathPlannerLogging.setLogActivePathCallback(
    //        (activePath) -> {
    //          Logger.recordOutput(
    //              "Odometry/Trajectory", activePath.toArray(new Pose2d[0]));
    //        });
    //    PathPlannerLogging.setLogTargetPoseCallback(
    //        (targetPose) -> {
    //          Logger.recordOutput("Odometry/TrajectorySetpoint", targetPose);
    //        });

    // Set up auto routines
    addOpMode(
        RobotMode.AUTONOMOUS,
        "A Side",
        "Autos",
        () -> new AutoOpMode(autos.ppA2CycleRightRegression()));
    addOpMode(
        RobotMode.AUTONOMOUS,
        "B Side",
        "Autos",
        () -> new AutoOpMode(autos.ppB2CycleRightRegression()));
    addOpMode(RobotMode.AUTONOMOUS, "8 Ball", "Autos", () -> new AutoOpMode(autos.eightBalls()));
    publishOpModes();

    // Configure the button bindings
    configureButtonBindings();

    drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO));
  }

  private void setupTunables() {
    TunableWatcher updater = new TunableWatcher();
    try (ScanResult scanResult =
        new ClassGraph()
            .enableClasspath()
            .acceptPackages("frc.robot")
            .enableClassInfo()
            .enableFieldInfo()
            .enableAnnotationInfo()
            .scan()) {
      List<ClassInfo> classInfos = new ArrayList<>();
      classInfos.addAll(
          scanResult.getClassesWithFieldAnnotation(Tunable.class.getName()).stream().toList());
      classInfos.addAll(
          scanResult.getClassesWithAnnotation(Tunable.class.getName()).stream().toList());
      for (var classInfo : classInfos) {
        try {
          if (classInfo.hasAnnotation(Tunable.class.getName())) {
            for (var fieldInfo : classInfo.getFieldInfo()) {
              String displayName;
              Unit unit = null;
              Class<?> fieldOwner = Class.forName(classInfo.getName());
              Field field = fieldOwner.getDeclaredField(fieldInfo.getName());
              field.setAccessible(true);
              Object defaultValue = field.get(null);
              displayName = classInfo.getName() + "/" + fieldInfo.getName();
              if (defaultValue instanceof Measure value) {
                unit = value.unit();
                TunableWatcher.addTunable(
                    fieldOwner,
                    fieldInfo.getName(),
                    displayName,
                    field.getType(),
                    Optional.ofNullable(unit),
                    defaultValue);
              } else if (defaultValue instanceof Double
                  || defaultValue instanceof Integer
                  || defaultValue instanceof Boolean) {
                TunableWatcher.addTunable(
                    fieldOwner,
                    fieldInfo.getName(),
                    displayName,
                    field.getType(),
                    Optional.empty(),
                    defaultValue);
              }
            }
          } else {
            for (var fieldInfo : classInfo.getFieldInfoWithAnnotation(Tunable.class.getName())) {
              String displayName = "";
              Unit unit = null;
              Class<?> fieldOwner = Class.forName(classInfo.getName());
              Field field = fieldOwner.getDeclaredField(fieldInfo.getName());
              field.setAccessible(true);
              Object defaultValue = field.get(null);
              for (var parameter :
                  fieldInfo.getAllAnnotationInfo(Tunable.class.getName()).getParameterValues()) {
                if (parameter.getName().equals("name")) {
                  if (parameter.getValue().equals("UseQualifiedName")) {
                    displayName = classInfo.getName() + "/" + fieldInfo.getName();
                  } else {
                    displayName = (String) parameter.getValue();
                  }
                } else if (parameter.getName().equals("unit")) {
                  String unitName = (String) parameter.getValue();
                  if (!unitName.equals("none")) {
                    unit = (Unit) Units.class.getField(unitName).get(null);
                  } else if (defaultValue instanceof Measure value) {
                    unit = value.unit();
                  }
                }
              }
              TunableWatcher.addTunable(
                  fieldOwner,
                  fieldInfo.getName(),
                  displayName,
                  field.getType(),
                  Optional.ofNullable(unit),
                  defaultValue);
            }
          }
        } catch (NoSuchFieldException | IllegalAccessException | ClassNotFoundException e) {
          throw new RuntimeException(e);
        }
      }
    }
    Thread thread = new Thread(updater);
    thread.setDaemon(true);
    thread.start();
  }

  private void configureButtonBindings() {
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -driverController.getLeftY(),
            () -> -driverController.getLeftX(),
            () -> -driverController.getRightX()));

    //    new Trigger(() -> driverController.getHID().getPOV() != -1)
    //        .whileTrue(drive.run(coro -> {
    //          int pov = driverController.getHID().getPOV();
    //
    //          switch (pov) {
    //            case 0 -> drive.runVelocity(new ChassisVelocities(SLOW_SPEED, 0, 0));
    //            case 90 -> drive.runVelocity(new ChassisVelocities(0, -SLOW_SPEED, 0));
    //            case 180 -> drive.runVelocity(new ChassisVelocities(-SLOW_SPEED, 0, 0));
    //            case 270 -> drive.runVelocity(new ChassisVelocities(0, SLOW_SPEED, 0));
    //            default -> drive.stop();
    //          }
    //        }).named("DriveWithDpad"));
  }

  public void updateContainerPeriodic() {
    RobotState.getInstance().updateLEDState();
  }

  private ZoneId getCurrentZone() {
    if (zone1.isInZoneForAlliance()) {
      return ZoneId.ZONE_1;
    }
    if (zone2.isInZoneForAlliance()) {
      return ZoneId.ZONE_2;
    }
    if (zone3.isInZoneForAlliance()) {
      return ZoneId.ZONE_3;
    }
    if (zone4.isInZoneForAlliance()) {
      return ZoneId.ZONE_4;
    }
    return ZoneId.NONE;
  }

  private Command zoneBasedShooter() {
    DoubleSupplier allianceY = () -> AllianceFlipUtil.applyY(drive.getPose().getY());

    return shooter.shootAtVelocity(
        switch (getCurrentZone()) {
          case NONE -> RPM.zero();
          case ZONE_1 -> Shooter.calculateSetpoint(getHubDistance());
          case ZONE_2 ->
              (allianceY.getAsDouble() > FieldConstants.fieldWidth / 2)
                  ? Shooter.calculateSetpoint(
                      Meters.of(
                          AllianceFlipUtil.apply(BBumpClosePose)
                              .getTranslation()
                              .getDistance((drive.getPose().getTranslation()))))
                  : Shooter.calculateSetpoint(
                      Meters.of(
                          AllianceFlipUtil.apply(AllianceFlipUtil.reflectY(BBumpClosePose))
                              .getTranslation()
                              .getDistance(drive.getPose().getTranslation())));
          case ZONE_3 ->
              Shooter.calculateSetpoint(
                  Meters.of(
                      AllianceFlipUtil.apply(BBumpFarPose)
                          .getTranslation()
                          .getDistance(drive.getPose().getTranslation())));
          case ZONE_4 ->
              Shooter.calculateSetpoint(
                  Meters.of(
                      AllianceFlipUtil.apply(AllianceFlipUtil.reflectY(BBumpFarPose))
                          .getTranslation()
                          .getDistance(drive.getPose().getTranslation())));
        });
  }

  private Command zoneBasedAim() {
    DoubleSupplier allianceY = () -> AllianceFlipUtil.applyY(drive.getPose().getY());

    return Command.noRequirements(
            coro -> {
              switch (getCurrentZone()) {
                case ZONE_1 -> coro.await(aimToHub());
                case ZONE_2 -> {
                  if (allianceY.getAsDouble() > FieldConstants.fieldWidth / 2) {
                    coro.await(
                        new RotateToOrientation()
                            .get(drive, AllianceFlipUtil.apply(BBumpClosePose)));
                  } else {
                    coro.await(
                        new RotateToOrientation()
                            .get(
                                drive,
                                AllianceFlipUtil.apply(AllianceFlipUtil.reflectY(BBumpClosePose))));
                  }
                }
                case ZONE_3 ->
                    coro.await(
                        new RotateToOrientation().get(drive, AllianceFlipUtil.apply(BBumpFarPose)));
                case ZONE_4 ->
                    coro.await(
                        new RotateToOrientation()
                            .get(
                                drive,
                                AllianceFlipUtil.apply(AllianceFlipUtil.reflectY(BBumpFarPose))));
                case NONE -> {}
              }
            })
        .named("Zone Based Aim");
  }

  private Distance getHubDistance() {
    return Meters.of(
        AllianceFlipUtil.apply(Hub.innerCenterPoint.toTranslation2d())
            .getDistance(
                drive
                    .getPose()
                    .transformBy(ShooterConstants.kShooterOffsetFromRobotCenter)
                    .getTranslation()));
  }

  public Command outtake() {
    return Command.noRequirements(
            coro -> {
              coro.fork(intake.outtake(), indexer.reverse(), magicCarpet.reverse());
              coro.park();
            })
        .named("Outtake");
  }

  public Command intake() {
    return intake.intake();
  }

  public Command index() {
    return indexer.run();
  }

  public Command shoot() {
    return Command.noRequirements(
            coro -> {
              coro.await(zoneBasedAim());
              coro.fork(zoneBasedShooter(), indexer.run());
              coro.park();
            })
        .named("Shoot");
  }

  public Command shootManual() {
    return shooter.shootAtVelocity(CLOSE_HUB_SHOOTER_RPM);
  }

  public Command retractIntake() {
    return intake.retract();
  }

  public Command driveToHub() {
    return new DriveToPose()
        .get(
            drive,
            () -> {
              Pose2d hubApproachPose =
                  AllianceFlipUtil.apply(
                      Hub.nearFace.transformBy(
                          new Transform2d(FRONT_HUB_OFFSET, 0.0, Rotation2d.fromDegrees(0.0))));
              var sameAsAlignAndShootHeading =
                  AllianceFlipUtil.apply(Hub.blueCenter)
                      .minus(hubApproachPose.getTranslation())
                      .getAngle();
              if (sameAsAlignAndShootHeading.isEmpty()) {
                sameAsAlignAndShootHeading = Optional.of(Rotation2d.ZERO);
              }
              return new Pose2d(hubApproachPose.getTranslation(), sameAsAlignAndShootHeading.get());
            });
  }

  private Command aimToHub() {
    return new DriveToPose()
        .get(
            drive,
            () ->
                new Pose2d(
                    drive.getPose().getX(),
                    drive.getPose().getY(),
                    AllianceFlipUtil.apply(Hub.blueCenter)
                        .plus(new Translation2d(-0.4, 0))
                        .minus(
                            drive
                                .getPose()
                                .transformBy(ShooterConstants.kShooterOffsetFromRobotCenter)
                                .getTranslation())
                        .getAngle()
                        .get()));
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    long periodicBeforeStart = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicBeforeUser();
    long userCodeStart = RobotController.getMonotonicTime();

    Scheduler.getDefault().run();

    updateContainerPeriodic();

    drive.applyOutputs();
    leds.periodic();

    // Check CAN status
    var canStatus = RobotController.getCANStatus(CANPort.CAN_D0);
    if (canStatus.transmitErrorCount > 0 || canStatus.receiveErrorCount > 0) {
      canErrorTimer.restart();
    }
    canErrorAlert.set(
        !canErrorTimer.hasElapsed(canErrorTimeThreshold)
            && !canInitialErrorTimer.hasElapsed(canErrorTimeThreshold));

    long userCodeEnd = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicAfterUser(
        userCodeEnd - userCodeStart, userCodeStart - periodicBeforeStart);

    Epilogue.update(this);
  }

  public void setPose() {
    drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.ZERO));
  }

  public Command followPath(String name) {
    return drive.followPath(name);
  }

  public void initPose(Pose2d pose) {
    drive.setPose(pose);
  }

  private enum ZoneId {
    NONE,
    ZONE_1,
    ZONE_2,
    ZONE_3,
    ZONE_4
  }
}
