package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.command3.EventTrigger;
import com.pathplanner.lib.path.EventMarker;
import com.pathplanner.lib.path.PathPlannerPath;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.DriveCommands;
import first.robot.mechanisms.swerve.DriveConstants;
import first.robot.mechanisms.swerve.GyroIO;
import first.robot.mechanisms.swerve.ModuleIO;
import first.robot.util.FieldFrame;
import first.robot.util.tunable.TunableConstants;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

class DriveRequestTest {
  private static Scheduler scheduler;
  private static Drive drive;
  private static DriveCommands driveCommands;

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    SimHooks.pauseTiming();
    scheduler = Scheduler.getDefault();
    TunableConstants.register(DriveConstants.class);

    drive =
        new Drive(
            new GyroIO() {},
            new ModuleIO.Sim(),
            new ModuleIO.Sim(),
            new ModuleIO.Sim(),
            new ModuleIO.Sim());
    driveCommands = new DriveCommands(drive);
  }

  @AfterAll
  static void tearDown() {
    scheduler.cancelAll();
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void reset() {
    setEnabled(true);
    scheduler.cancelAll();
    loop(50);
    drive.setPose(Pose2d.ZERO);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private static void loop() {
    SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
    scheduler.run();
    drive.applyOutputs();
  }

  private static void loop(int times) {
    for (int i = 0; i < times; i++) {
      loop();
    }
  }

  private static void runToCompletion(Command command, int maxLoops) {
    scheduler.schedule(command);
    for (int i = 0; i < maxLoops && scheduler.isScheduledOrRunning(command); i++) {
      loop();
    }
    assertFalse(scheduler.isScheduledOrRunning(command), command.name() + " did not finish");
  }

  private static double speed() {
    ChassisVelocities velocities = drive.getChassisVelocities();
    return Math.hypot(velocities.vx, velocities.vy);
  }

  @Test
  void velocityRequestIsFieldRelative() {
    drive.setPose(new Pose2d(0.0, 0.0, Rotation2d.CCW_PI_2));
    Command driveAlongX =
        drive
            .run(
                coroutine -> {
                  while (true) {
                    drive.drive(new ChassisVelocities(1.0, 0.0, 0.0));
                    coroutine.yield();
                  }
                })
            .named("Test.DriveAlongX");
    scheduler.schedule(driveAlongX);
    loop(100);

    assertEquals(Drive.DriveMode.DRIVE, drive.getMode());
    assertTrue(drive.getPose().getX() > 1.5, "moved along field +X: " + drive.getPose());
    assertEquals(0.0, drive.getPose().getY(), 0.1);
    assertEquals(90.0, drive.getRotation().getDegrees(), 3.0);
  }

  @Test
  void arrivedFlagClearsWhenTheTargetChanges() {
    Pose2d first = new Pose2d(0.5, 0.0, Rotation2d.ZERO);
    Pose2d second = new Pose2d(1.5, 0.0, Rotation2d.ZERO);
    runToCompletion(driveCommands.driveToPose(() -> first), 400);
    for (int i = 0; i < 100 && !drive.isAligned(); i++) {
      drive.alignTo(first);
      SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
      drive.applyOutputs();
    }
    assertTrue(drive.isAligned());

    drive.alignTo(second);
    assertFalse(drive.isAligned(), "not aligned to a target it has not reached");
    drive.alignTo(second);
    drive.applyOutputs();
    assertFalse(drive.isAligned());
  }

  @Test
  void mostRecentRequestWins() {
    drive.drive(new ChassisVelocities(1.0, 0.0, 0.0));
    drive.alignTo(new Pose2d(1.0, 0.0, Rotation2d.ZERO));
    drive.drive(new ChassisVelocities(0.0, -1.0, 0.0));
    drive.applyOutputs();
    assertEquals(Drive.DriveMode.DRIVE, drive.getMode());
  }

  @Test
  void alignDrivesToThePoseAndFinishes() {
    Pose2d target = new Pose2d(1.5, 1.0, Rotation2d.CCW_PI_2);
    Command align = driveCommands.driveToPose(() -> target);
    scheduler.schedule(align);
    loop();
    assertEquals(Drive.DriveMode.ALIGN, drive.getMode());

    runToCompletion(align, 500);
    assertEquals(0.0, drive.getPose().getTranslation().getDistance(target.getTranslation()), 0.03);
    assertEquals(90.0, drive.getRotation().getDegrees(), 2.0);
  }

  @Test
  void secondAlignStartsItsProfileAgain() {
    runToCompletion(driveCommands.driveToPose(() -> new Pose2d(1.0, 0.0, Rotation2d.ZERO)), 500);

    Pose2d second = new Pose2d(-1.0, 0.5, Rotation2d.ZERO);
    Command align = driveCommands.driveToPose(() -> second);
    scheduler.schedule(align);
    loop(2);
    assertTrue(speed() < 0.5, "the second align accelerates from rest, speed was " + speed());
    runToCompletion(align, 500);
    assertEquals(0.0, drive.getPose().getTranslation().getDistance(second.getTranslation()), 0.03);
  }

  @Test
  void aimTurnsToTheTargetAndFinishes() {
    Command aim =
        drive
            .run(
                coroutine -> {
                  do {
                    drive.aim(new ChassisVelocities(), new Pose2d(0.0, 5.0, Rotation2d.ZERO));
                    coroutine.yield();
                  } while (!drive.atRequestedState());
                })
            .named("Test.Aim");
    scheduler.schedule(aim);
    loop();
    assertEquals(Drive.DriveMode.AIM, drive.getMode());

    runToCompletion(aim, 500);
    assertEquals(90.0, drive.getRotation().getDegrees(), 3.0);
    assertEquals(0.0, drive.getPose().getTranslation().getNorm(), 0.1);
  }

  @Test
  void dashboardEditReachesTheHeadingControllerWithoutAnyMechanismCall() {
    Command aim =
        drive
            .run(
                coroutine -> {
                  while (true) {
                    drive.aim(new ChassisVelocities(), new Pose2d(0.0, 5.0, Rotation2d.ZERO));
                    coroutine.yield();
                  }
                })
            .named("Test.AimForever");
    scheduler.schedule(aim);
    loop(2);
    assertFalse(drive.isAimed(), "a quarter turn away");

    double tolerance = DriveConstants.HEADING_TOLERANCE_DEG;
    setHeadingTolerance(180.0);
    loop();
    assertTrue(drive.isAimed(), "the wider tolerance reached the controller");

    setHeadingTolerance(tolerance);
    loop();
    assertFalse(drive.isAimed());
  }

  private static void setHeadingTolerance(double degrees) {
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    nt.getEntry(TunableConstants.keyFor(DriveConstants.class, "HEADING_TOLERANCE_DEG"))
        .setDouble(degrees);
    nt.flushLocal();
    TunableConstants.pollForTesting();
    TunableConstants.update();
  }

  @Test
  void aimKeepsFacingTheTargetPoseAsTheRobotMoves() {
    Pose2d target = new Pose2d(3.0, 3.0, Rotation2d.ZERO);
    Command aim =
        drive
            .run(
                coroutine -> {
                  while (true) {
                    drive.aim(new ChassisVelocities(1.0, 0.0, 0.0), target);
                    coroutine.yield();
                  }
                })
            .named("Test.AimAtPose");
    scheduler.schedule(aim);
    loop(100);

    Pose2d pose = drive.getPose();
    assertTrue(pose.getX() > 1.5, "kept driving: " + pose);
    double expected =
        Math.toDegrees(Math.atan2(target.getY() - pose.getY(), target.getX() - pose.getX()));
    assertEquals(expected, pose.getRotation().getDegrees(), 5.0);
  }

  @Test
  void aimPassesTheTranslationThrough() {
    Command aimWhileDriving =
        drive
            .run(
                coroutine -> {
                  while (true) {
                    drive.aim(
                        new ChassisVelocities(0.0, 1.0, 0.0),
                        new Pose2d(0.0, 50.0, Rotation2d.ZERO));
                    coroutine.yield();
                  }
                })
            .named("Test.AimWhileDriving");
    scheduler.schedule(aimWhileDriving);
    loop(100);

    assertTrue(drive.isAimed());
    assertTrue(drive.getPose().getY() > 1.5, "moved along field +Y: " + drive.getPose());
    assertEquals(0.0, drive.getPose().getX(), 0.15);
  }

  @Test
  void followDrivesThePathAndFinishes() throws Exception {
    PathPlannerPath path = PathPlannerPath.fromPathFile("A-Cycle1");
    Pose2d start = FieldFrame.fromBlueCorner(path.getStartingHolonomicPose().orElseThrow());
    Pose2d end = FieldFrame.fromBlueCorner(path.getPathPoses().get(path.getPathPoses().size() - 1));
    drive.setPose(start);

    Command follow = driveCommands.followPath("A-Cycle1");
    scheduler.schedule(follow);
    loop();
    assertEquals(Drive.DriveMode.FOLLOW, drive.getMode());
    assertFalse(drive.isPathFinished());

    runToCompletion(follow, 1500);
    assertTrue(start.getTranslation().getDistance(end.getTranslation()) > 1.0);
    assertEquals(0.0, drive.getPose().getTranslation().getDistance(end.getTranslation()), 0.25);
  }

  @Test
  void pathEventMarkersFireTheirTriggersWhileFollowing() throws Exception {
    PathPlannerPath file = PathPlannerPath.fromPathFile("A-Cycle1");
    PathPlannerPath path =
        new PathPlannerPath(
            file.getWaypoints(),
            file.getRotationTargets(),
            file.getPointTowardsZones(),
            file.getConstraintZones(),
            List.of(new EventMarker("TestEvent", 0.5)),
            file.getGlobalConstraints(),
            file.getIdealStartingState(),
            file.getGoalEndState(),
            file.isReversed());
    drive.setPose(FieldFrame.fromBlueCorner(file.getStartingHolonomicPose().orElseThrow()));

    AtomicInteger fired = new AtomicInteger();
    new EventTrigger("TestEvent")
        .onTrue(Command.noRequirements(coroutine -> fired.incrementAndGet()).named("Test.Event"));

    Command follow = driveCommands.followPath(path);
    scheduler.schedule(follow);
    loop(5);
    assertEquals(0, fired.get(), "not before the marker");

    runToCompletion(follow, 1500);
    assertEquals(1, fired.get());
  }

  @Test
  void disablingStopsTheRobotAndClearsTheRequest() {
    scheduler.cancelAll();
    drive.drive(new ChassisVelocities(2.0, 0.0, 0.0));
    loop(1);
    drive.drive(new ChassisVelocities(2.0, 0.0, 0.0));
    drive.applyOutputs();
    for (int i = 0; i < 50; i++) {
      SimHooks.stepTiming(Constants.LOOP_PERIOD_SECONDS);
      scheduler.run();
      drive.drive(new ChassisVelocities(2.0, 0.0, 0.0));
      drive.applyOutputs();
    }
    assertTrue(speed() > 1.0, "driving before the disable, speed was " + speed());

    setEnabled(false);
    loop(50);
    assertEquals(0.0, speed(), 0.05);

    setEnabled(true);
    loop(25);
    assertEquals(0.0, speed(), 0.05);
  }
}
