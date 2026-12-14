package first.robot.commands.auto;

import first.robot.commands.CommandFactory;
import first.robot.mechanisms.swerve.Drive;
import first.robot.util.AllianceFlipUtil;
import java.util.function.Consumer;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

public class Autos {
  private final Drive drive;
  private final CommandFactory commands;

  public Autos(Drive drive, CommandFactory commands) {
    this.drive = drive;
    this.commands = commands;
  }

  private Command routine(String name, Consumer<AutoScript> timeline) {
    return drive.run(coroutine -> timeline.accept(new AutoScript(coroutine))).named("Auto." + name);
  }

  private Command driveTo(Pose2d bluePose) {
    return commands.drive.driveToPose(() -> AllianceFlipUtil.apply(bluePose));
  }
}
