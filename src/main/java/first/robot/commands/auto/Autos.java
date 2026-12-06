package first.robot.commands.auto;

import static org.wpilib.units.Units.Meters;

import first.robot.commands.CommandFactory;
import first.robot.mechanisms.swerve.Drive;
import first.robot.util.AllianceFlipUtil;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

public class Autos {
  public record AutoPositions(
      Pose2d center,
      Pose2d intakeSimple,
      Pose2d overBumpNeutral,
      Pose2d overBumpAlliance,
      Pose2d overBumpAllianceAlt,
      Pose2d shootFromCorner) {}

  private final AutoPositions poseA =
      new AutoPositions(
          new Pose2d(3.457, 4.941, new Rotation2d(Units.degreesToRadians(-55.305))),
          new Pose2d(7.7052903175354, 5.8276801109313965, Rotation2d.fromDegrees(0.0)),
          new Pose2d(6.1, 5.574310302734375, Rotation2d.fromDegrees(0)),
          new Pose2d(3.0666706562042236, 5.574310302734375, Rotation2d.fromDegrees(0.0)),
          new Pose2d(3.086160182952881, 5.437880039215088, Rotation2d.fromDegrees(0)),
          new Pose2d(
              3.086160182952881, 5.437880039215088, Rotation2d.fromRadians(-0.7553977556351216)));

  private final AutoPositions poseB =
      new AutoPositions(
          AllianceFlipUtil.reflectY(poseA.center),
          AllianceFlipUtil.reflectY(poseA.intakeSimple),
          AllianceFlipUtil.reflectY(poseA.overBumpNeutral),
          AllianceFlipUtil.reflectY(poseA.overBumpAlliance),
          AllianceFlipUtil.reflectY(poseA.overBumpAllianceAlt),
          AllianceFlipUtil.reflectY(poseA.shootFromCorner));

  private static final double CORNER_RPM = 1240;
  private static final double CORNER_OVER_BUMP_RPM = 1250;

  private static final double FIRST_CYCLE_END_DISTANCE = 2.769;
  private static final double SECOND_CYCLE_END_DISTANCE = 2.869;
  private static final double DEPOT_END_DISTANCE = 3.185;
  private static final double DEPOT_FROM_CENTER_END_DISTANCE = 4.285;

  private static final double INTAKE_TUCKED_POS = 0.0;

  private static final double TUCK_DELAY = 2;

  private final Drive drive;
  private final CommandFactory commands;

  public Autos(Drive drive, CommandFactory commands) {
    this.drive = drive;
    this.commands = commands;
  }

  private static final Supplier<Pose2d> startAside =
      () -> AllianceFlipUtil.apply(new Pose2d(4.295, 7.531, new Rotation2d(0.000)));
  private static final Supplier<Pose2d> startBside =
      () -> AllianceFlipUtil.apply(new Pose2d(4.295, 0.538, new Rotation2d(0.000)));
  private static final Supplier<Pose2d> center =
      () -> AllianceFlipUtil.apply(new Pose2d(3.581, 4.027, Rotation2d.PI));

  private Command routine(String name, Consumer<AutoScript> timeline) {
    return commands.owningMechanisms(
        "Auto." + name, coroutine -> timeline.accept(new AutoScript(coroutine)));
  }

  private static Command step(String name, Consumer<AutoScript> timeline) {
    return Command.noRequirements(coroutine -> timeline.accept(new AutoScript(coroutine)))
        .named("Auto." + name);
  }

  private Command driveTo(Pose2d bluePose) {
    return commands.drive.driveToPose(() -> AllianceFlipUtil.apply(bluePose));
  }

  private Command spinUpForHub() {
    return commands.shooter.spinUpForDistance(commands.hubDistance());
  }

  private Command spinUpForDistance(double meters) {
    return commands.shooter.spinUpForDistance(() -> Meters.of(meters));
  }

  public Command ppA1CycleRegression() {
    return firstCycle("A-Cycle1", startAside);
  }

  public Command ppB1CycleRegression() {
    return firstCycle("B-Cycle1", startBside);
  }

  public Command ppA2CycleRightRegression() {
    return twoCycles("A-Cycle1", "A-Cycle2", startAside);
  }

  public Command ppB2CycleRightRegression() {
    return twoCycles("B-Cycle1", "B-Cycle2", startBside);
  }

  public Command ppDepotOutpost() {
    return routine(
        "DepotOutpost",
        auto -> {
          drive.setPose(center.get());
          auto.runWhile(commands.drive.followPath("Depot+Outpost"), 15.5, funnelThenIntake());
          aimAtHub(auto);
          auto.run(shootWhileAiming(0.4, 0.4), 1.6);
        });
  }

  private Command funnelThenIntake() {
    return step(
        "FunnelThenIntake",
        auto -> {
          auto.run(commands.intake.funnelAndIntake(), 4.5);
          auto.start(commands.intake.extendAndIntake());
          auto.pause(1.2);
          auto.run(spinUpForDistance(DEPOT_FROM_CENTER_END_DISTANCE));
        });
  }

  public Command ppDepot() {
    return routine(
        "Depot",
        auto -> {
          auto.run(eightBalls(), 8.2);
          auto.runWhile(
              commands.drive.followPath("Depot+Outpost"),
              14.5,
              commands.intake.extendAndIntake(),
              spinUpForDistance(DEPOT_END_DISTANCE));
          aimAtHub(auto);
          auto.run(shootWhileAiming(0.9, 0.9));
        });
  }

  private Command firstCycle(String path, Supplier<Pose2d> startPose) {
    return routine(
        "Cycle[" + path + "]",
        auto -> {
          drive.setPose(startPose.get());
          auto.runWhile(
              commands.drive.followPath(path),
              15.5,
              intakeThenSpinUp(5.5, 5.7, FIRST_CYCLE_END_DISTANCE));
          aimAtHub(auto);
          auto.run(shootWhileAiming(0.4, 0.4), 1.6);
        });
  }

  private Command twoCycles(String firstPath, String secondPath, Supplier<Pose2d> startPose) {
    return routine(
        "TwoCycles[" + firstPath + ", " + secondPath + "]",
        auto -> {
          auto.run(firstCycle(firstPath, startPose), 14.5);
          auto.run(commands.stopShootingAuto(), 0.1);

          auto.runWhile(
              commands.drive.followPath(secondPath),
              14.5,
              intakeThenSpinUp(5.5, 5.5, SECOND_CYCLE_END_DISTANCE));
          aimAtHub(auto);
          auto.run(shootWhileAiming(0.4, 0.7));
        });
  }

  private Command intakeThenSpinUp(double intakeSeconds, double spinUpAt, double shotDistance) {
    return step(
        "IntakeThenSpinUp",
        auto -> {
          auto.run(commands.intake.extendAndIntake(), intakeSeconds);
          auto.pause(spinUpAt - intakeSeconds);
          auto.run(spinUpForDistance(shotDistance));
        });
  }

  private void aimAtHub(AutoScript auto) {
    auto.runWhile(commands.aimToHub(), 1, spinUpForHub());
  }

  private Command shootWhileAiming(double feedDelay, double intakeDelay) {
    return step(
        "ShootWhileAiming",
        auto -> {
          auto.start(spinUpForHub(), keepAimingAtHub());
          auto.pause(feedDelay);
          auto.start(commands.feedUp());
          auto.pause(intakeDelay - feedDelay);
          auto.start(commands.intake.slowlyBringIn());
          auto.hold();
        });
  }

  private Command keepAimingAtHub() {
    return step(
        "KeepAimingAtHub",
        auto -> {
          while (true) {
            auto.run(commands.aimToHub(), 1);
            auto.nextLoop();
          }
        });
  }

  public Command accManualAuto() {
    return collectThenShootAtHub(poseA);
  }

  public Command bccManualAuto() {
    return collectThenShootAtHub(poseB);
  }

  public Command accManualAutoAlt() {
    return collectThenShootFromCorner(poseA);
  }

  public Command bccManualAutoAlt() {
    return collectThenShootFromCorner(poseB);
  }

  public Command accManualAutoOverBump() {
    return collectShootAndGoBack(poseA);
  }

  public Command bccManualAutoOverBump() {
    return collectShootAndGoBack(poseB);
  }

  public Command eightBalls() {
    return routine(
        "EightBalls",
        auto -> {
          auto.runWhile(commands.driveToHub(), 3.0, spinUpForHub());

          auto.start(spinUpForHub());
          auto.pause(1);
          auto.start(commands.feedUp());
          auto.pause(4.2);
        });
  }

  private Command collectThenShootAtHub(AutoPositions poses) {
    return routine(
        "CollectThenShootAtHub",
        auto -> {
          collectAndReturn(auto, poses, 5);
          auto.runWhile(commands.driveToHub(), 3, commands.shooter.spinUpHub());
          shootAndTuck(auto, commands.shooter.spinUpHub());
          auto.hold();
        });
  }

  private Command collectThenShootFromCorner(AutoPositions poses) {
    return routine(
        "CollectThenShootFromCorner",
        auto -> {
          collectAndReturn(auto, poses, 3.5);
          auto.runWhile(driveTo(poses.shootFromCorner), 2, commands.shooter.spinUp(CORNER_RPM));
          shootAndTuck(auto, commands.shooter.spinUp(CORNER_RPM));
          auto.hold();
        });
  }

  private Command collectShootAndGoBack(AutoPositions poses) {
    return routine(
        "CollectShootAndGoBack",
        auto -> {
          collectAndReturn(auto, poses, 3.5);
          auto.runWhile(
              driveTo(poses.shootFromCorner), 2, commands.shooter.spinUp(CORNER_OVER_BUMP_RPM));
          auto.run(shootFromCorner(), 5);

          auto.run(commands.intake.stopRollers(), 0.05);
          auto.run(commands.shooter.stop());
          auto.run(driveTo(poses.overBumpAllianceAlt), 2);
          auto.runWhile(driveTo(poses.intakeSimple), 3.5, commands.intake.extendAndIntake());
        });
  }

  private Command shootFromCorner() {
    return step(
        "ShootFromCorner",
        auto -> {
          shootAndTuck(auto, commands.shooter.spinUp(CORNER_OVER_BUMP_RPM));
          auto.hold();
        });
  }

  private void collectAndReturn(AutoScript auto, AutoPositions poses, double returnTimeout) {
    auto.runWhile(driveTo(poses.intakeSimple), 5, commands.intake.extendAndIntake());
    auto.run(driveTo(poses.overBumpAllianceAlt), returnTimeout);
    auto.run(commands.intake.stopRollers(), 0.05);
  }

  private void shootAndTuck(AutoScript auto, Command spinUp) {
    auto.start(spinUp, commands.feedUp());
    auto.pause(TUCK_DELAY);
    auto.start(commands.intake.extendToAngleAndIntake(() -> INTAKE_TUCKED_POS));
  }
}
