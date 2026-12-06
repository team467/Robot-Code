package first.robot.opmodes.teleop;

import first.robot.Robot;
import first.robot.commands.CommandFactory;
import first.robot.constants.FieldConstants;
import first.robot.mechanisms.intake.IntakeConstants;
import first.robot.mechanisms.shooter.ShooterConstants;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.GenericHID;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.POVDirection;

final class TeleopBindings {
  private static final double TRIGGER_THRESHOLD = 0.1;
  private static final double INTAKE_TRIGGER_THRESHOLD = 0.2;
  private static final double INTAKING_RUMBLE = 0.2;

  private TeleopBindings() {}

  static void bindCommon(Robot robot) {
    CommandGamepad driver = robot.driverController;
    CommandGamepad operator = robot.operatorController;
    CommandFactory commands = robot.commands;

    robot.drive.setDefaultCommand(commands.drive.driverControl(driver));

    Trigger intaking = new Trigger(robot.intake::isIntaking);
    intaking.onTrue(rumble(driver, INTAKING_RUMBLE));
    intaking.onFalse(rumble(driver, 0.0));

    driver.start().onTrue(commands.drive.resetHeading());
    new Trigger(() -> pov(driver) != POVDirection.CENTER)
        .whileTrue(commands.drive.driveWithDpad(() -> pov(driver)));
    driver.faceLeft().toggleOnTrue(commands.zoneBasedAim());
    driver.faceUp().toggleOnTrue(commands.intake.collapseAndIntake());

    driver.rightTrigger(TRIGGER_THRESHOLD).whileTrue(commands.shoot());
    driver.leftTrigger(INTAKE_TRIGGER_THRESHOLD).toggleOnTrue(commands.intake.runRollers());

    driver
        .rightStick()
        .whileTrue(
            commands.drive.aimAssist(
                driver, () -> FieldConstants.targetHub().orElseGet(robot.drive::getPose)));

    operator
        .leftTrigger(TRIGGER_THRESHOLD)
        .toggleOnTrue(commands.shooter.spinUpForDistance(commands.hubDistance()));
    Trigger operatorShoot = operator.rightTrigger(TRIGGER_THRESHOLD);
    operatorShoot.and(operator.dpadUp().negate()).toggleOnTrue(commands.zoneBasedShooter());
    operatorShoot.and(operator.dpadUp()).toggleOnTrue(commands.shooter.spinUpHub());
    operator.faceUp().whileTrue(commands.indexer.reverse());
    operator.faceLeft().whileTrue(commands.intake.outtakeRollers());
    operator.dpadRight().whileTrue(commands.shooter.setVoltage(() -> ShooterConstants.KS + 1));
  }

  static void bindAutoMode(Robot robot) {
    CommandGamepad driver = robot.driverController;
    CommandFactory commands = robot.commands;

    Trigger raiseIntake = driver.leftBumper().and(robot.intake::isDeployed);
    Trigger lowerIntake = driver.leftBumper().and(() -> !robot.intake.isDeployed());
    raiseIntake.and(() -> !robot.shooter.isAtSetpoint()).toggleOnTrue(commands.intake.stow());
    raiseIntake
        .and(robot.shooter::isAtSetpoint)
        .toggleOnTrue(commands.intake.slowlyBringInWithoutRollers());
    lowerIntake.toggleOnTrue(commands.intake.extend());

    driver.rightBumper().toggleOnTrue(commands.driveToHub());
  }

  static void bindManualMode(Robot robot) {
    CommandGamepad driver = robot.driverController;
    CommandFactory commands = robot.commands;

    driver
        .leftBumper()
        .whileTrue(commands.intake.runExtendVolts(() -> -IntakeConstants.MANUAL_EXTEND_VOLTS));
    driver.leftBumper().onFalse(commands.intake.stopExtend());
    driver
        .rightBumper()
        .whileTrue(commands.intake.runExtendVolts(() -> IntakeConstants.MANUAL_EXTEND_VOLTS));
    driver.rightBumper().onFalse(commands.intake.stopExtend());

    driver.faceDown().onTrue(commands.intake.resetExtendPosition());
  }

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
