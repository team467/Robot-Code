package first.robot.util;

import static first.robot.mechanisms.shooter.ShooterConstants.SHOOTER_OFFSET_FROM_ROBOT_CENTER;
import static org.wpilib.units.Units.Meters;

import first.robot.constants.FieldConstants;
import first.robot.constants.FieldConstants.Hub;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.swerve.Drive;
import first.robot.util.Zone.Tuple2d;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Distance;

public class ShotTargeting {
  public enum ZoneId {
    NONE,
    ZONE_1,
    ZONE_2,
    ZONE_3,
    ZONE_4
  }

  private static final Pose2d BUMP_CLOSE_POSE =
      new Pose2d(4.415811061859131, 5.599213600158691, Rotation2d.ZERO);
  private static final Pose2d BUMP_FAR_POSE =
      new Pose2d(11.334761619567871, 5.599213600158691, Rotation2d.ZERO);

  private static final double FRONT_HUB_OFFSET = Units.inchesToMeters(70.0);

  private final Drive drive;
  private final ShooterLeadCompensator leadCompensator;

  private final Zone zone1;
  private final Zone zone2;
  private final Zone zone3;
  private final Zone zone4;

  public ShotTargeting(Drive drive, Shooter shooter) {
    this.drive = drive;
    this.leadCompensator = new ShooterLeadCompensator(drive, shooter);

    Supplier<Pose2d> pose = drive::getPose;
    zone1 =
        new Zone(pose, new Tuple2d(0.0, 0.0), new Tuple2d(3.993527889251709, 8.100430488586426));
    zone2 =
        new Zone(
            pose,
            new Tuple2d(4.307533264160156, 8.04629135131836),
            new Tuple2d(11.9086332321167, 0));
    zone3 =
        new Zone(
            pose,
            new Tuple2d(13.69521713256836, 4.061668872833252),
            new Tuple2d(16.51043891906738, 8.078774452209473));
    zone4 =
        new Zone(
            pose,
            new Tuple2d(13.69521713256836, 4.061668872833252),
            new Tuple2d(16.564579010009766, 0));

    Scheduler.getDefault().addPeriodic(this::log);
  }

  public ZoneId getCurrentZone() {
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

  public Optional<Translation2d> zoneTarget(ZoneId zone) {
    return switch (zone) {
      case ZONE_1 -> Optional.of(hubCenter());
      case ZONE_2 ->
          Optional.of(flipped(onUpperHalf() ? BUMP_CLOSE_POSE : mirrored(BUMP_CLOSE_POSE)));
      case ZONE_3 -> Optional.of(flipped(BUMP_FAR_POSE));
      case ZONE_4 -> Optional.of(flipped(mirrored(BUMP_FAR_POSE)));
      case NONE -> Optional.empty();
    };
  }

  public Translation2d hubCenter() {
    return AllianceFlipUtil.apply(Hub.INNER_CENTER_POINT.toTranslation2d());
  }

  public Translation2d shooterPosition() {
    return drive.getPose().transformBy(SHOOTER_OFFSET_FROM_ROBOT_CENTER).getTranslation();
  }

  public Supplier<Distance> hubDistance() {
    return shooterDistanceTo(this::hubCenter);
  }

  public Supplier<Distance> shooterDistanceTo(Supplier<Translation2d> target) {
    return () -> Meters.of(shooterPosition().getDistance(target.get()));
  }

  public Supplier<Distance> robotDistanceTo(Translation2d target) {
    return () -> Meters.of(drive.getPose().getTranslation().getDistance(target));
  }

  public Rotation2d headingToHub() {
    return headingFrom(shooterPosition(), hubCenter());
  }

  public Pose2d hubApproachPose() {
    Translation2d approach =
        AllianceFlipUtil.apply(
                Hub.NEAR_FACE.transformBy(new Transform2d(FRONT_HUB_OFFSET, 0.0, Rotation2d.ZERO)))
            .getTranslation();
    return new Pose2d(approach, headingFrom(approach, AllianceFlipUtil.apply(Hub.BLUE_CENTER)));
  }

  private Rotation2d headingFrom(Translation2d from, Translation2d target) {
    return target.minus(from).getAngle().orElse(drive.getRotation());
  }

  private boolean onUpperHalf() {
    return AllianceFlipUtil.applyY(drive.getPose().getY()) > FieldConstants.FIELD_WIDTH / 2;
  }

  private static Pose2d mirrored(Pose2d pose) {
    return AllianceFlipUtil.reflectY(pose);
  }

  private static Translation2d flipped(Pose2d pose) {
    return AllianceFlipUtil.apply(pose).getTranslation();
  }

  private void log() {
    Logger.recordOutput("Orchestrator/Pose", drive.getPose());
    Logger.recordOutput("Orchestrator/CurrentZone", getCurrentZone().name());

    var leadCompensated = leadCompensator.shootWhileDriving(hubCenter());
    Logger.recordOutput(
        "Orchestrator/Target",
        new Pose2d(
            leadCompensated.target().getX(), leadCompensated.target().getY(), Rotation2d.ZERO));
    Logger.recordOutput("Orchestrator/DistanceToHub", leadCompensated.distance());
    Logger.recordOutput("Orchestrator/ShooterPosition", leadCompensator.shooterPose());
  }
}
