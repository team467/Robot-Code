package first.robot.commands;

import static org.wpilib.units.Units.RadiansPerSecond;

import first.robot.commands.auto.RotateToOrientation;
import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.indexer.IndexerCommands;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.intake.IntakeCommands;
import first.robot.mechanisms.magiccarpet.MagicCarpet;
import first.robot.mechanisms.magiccarpet.MagicCarpetCommands;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.shooter.ShooterCommands;
import first.robot.mechanisms.shooter.ShooterConstants;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.DriveCommands;
import first.robot.util.ShotTargeting;
import first.robot.util.ShotTargeting.ZoneId;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.ParallelGroupBuilder;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;

public class CommandFactory {
  public final DriveCommands drive;
  public final IntakeCommands intake;
  public final ShooterCommands shooter;
  public final IndexerCommands indexer;
  public final MagicCarpetCommands magicCarpet;

  private final Drive driveMechanism;
  private final Intake intakeMechanism;
  private final Shooter shooterMechanism;
  private final Indexer indexerMechanism;
  private final ShotTargeting targeting;

  public CommandFactory(
      Drive drive, MagicCarpet magicCarpet, Shooter shooter, Indexer indexer, Intake intake) {
    this.driveMechanism = drive;
    this.shooterMechanism = shooter;
    this.indexerMechanism = indexer;
    this.intakeMechanism = intake;
    this.targeting = new ShotTargeting(drive, shooter);

    this.drive = new DriveCommands(drive);
    this.intake = new IntakeCommands(intake);
    this.shooter = new ShooterCommands(shooter);
    this.indexer = new IndexerCommands(indexer);
    this.magicCarpet = new MagicCarpetCommands(magicCarpet);
  }

  public Command owningMechanisms(String name, Consumer<Coroutine> body) {
    return Command.requiring(driveMechanism, intakeMechanism, shooterMechanism, indexerMechanism)
        .executing(body)
        .named(name);
  }

  public Command driveToHub() {
    return drive.driveToPose(targeting::hubApproachPose);
  }

  public Command aimToHub() {
    return drive.driveToPose(
        () -> new Pose2d(driveMechanism.getPose().getTranslation(), targeting.headingToHub()));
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
                coroutine.await(RotateToOrientation.facing(driveMechanism, target::get));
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
                coroutine.await(shooter.spinUpForDistance(hubDistance()));
              } else if (target.isPresent()) {
                coroutine.await(shooter.spinUpForDistance(targeting.robotDistanceTo(target.get())));
              }
            })
        .named("Robot.ZoneBasedShooter");
  }

  private boolean shooterSpinning() {
    return shooterMechanism.getSetpoint().gt(RadiansPerSecond.of(0));
  }

  public Command feedUp() {
    return Command.noRequirements(
            coroutine -> {
              coroutine.waitUntil(
                  shooterMechanism::isReadyToShoot, ShooterConstants.FEED_SPINUP_TIMEOUT);
              if (shooterSpinning()) {
                coroutine.await(
                    indexer.run().until(() -> !shooterSpinning()).named("Robot.FeedUp.Run"));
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
                      .optional(intake.slowlyBringInThenShake())
                      .named("Robot.Shoot.FeedAndCollapse"));
            })
        .named("Robot.Shoot");
  }

  public Command stopShootingAuto() {
    return Command.parallel(indexer.stop(), shooter.stop()).named("Robot.StopShooting");
  }
}
