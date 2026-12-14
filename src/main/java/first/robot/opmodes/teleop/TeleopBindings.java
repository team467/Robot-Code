package first.robot.opmodes.teleop;

import first.robot.Constants;
import first.robot.Robot;
import first.robot.commands.CommandFactory;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.POVDirection;

final class TeleopBindings {
  private TeleopBindings() {}

  static void bindCommon(Robot robot) {
    CommandGamepad driver = robot.driverController;
    CommandFactory commands = robot.commands;

    if (Constants.TANK_DRIVE) {
      robot.tank.setDefaultCommand(commands.tank.driverControl(driver));
    } else {
      robot.drive.setDefaultCommand(commands.drive.driverControl(driver));
      driver.start().onTrue(commands.drive.resetHeading());
      new Trigger(() -> pov(driver) != POVDirection.CENTER)
          .whileTrue(commands.drive.driveWithDpad(() -> pov(driver)));
    }
  }

  static void bindAutoMode(Robot robot) {}

  static void bindManualMode(Robot robot) {}

  private static POVDirection pov(CommandGamepad controller) {
    return controller.getHID().getHID().getPOV();
  }

  private static Command rumble(CommandGamepad controller, double value) {
    return Command.noRequirements(
            coroutine -> {
              GenericHID hid = controller.getHID().getHID();
              hid.setRumble(RumbleType.LEFT_RUMBLE, value);
              hid.setRumble(RumbleType.RIGHT_RUMBLE, value);
            })
        .named("Rumble[" + value + "]");
  }
}
