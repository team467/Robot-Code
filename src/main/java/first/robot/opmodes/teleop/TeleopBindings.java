package first.robot.opmodes.teleop;

import first.robot.Robot;
import first.robot.RobotCommands;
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
    RobotCommands commands = robot.commands;

    robot.drive.setDefaultCommand(commands.driverControl(driver));

    Trigger intaking = new Trigger(robot.intake::isIntaking);
    intaking.onTrue(rumble(driver, INTAKING_RUMBLE));
    intaking.onFalse(rumble(driver, 0.0));

    driver.start().onTrue(commands.resetHeading());
    new Trigger(() -> pov(driver) != POVDirection.CENTER)
        .whileTrue(commands.driveWithDpad(() -> pov(driver)));
    driver.faceLeft().toggleOnTrue(commands.zoneBasedAim());
    driver.faceUp().toggleOnTrue(commands.collapseAndIntake());

    driver.rightTrigger(TRIGGER_THRESHOLD).whileTrue(commands.shoot());
    driver.leftTrigger(INTAKE_TRIGGER_THRESHOLD).toggleOnTrue(commands.runRollers());

    driver
        .rightStick()
        .whileTrue(
            commands.aimAssist(
                driver, () -> FieldConstants.targetHub().orElseGet(robot.drive::getPose)));

    operator
        .leftTrigger(TRIGGER_THRESHOLD)
        .toggleOnTrue(commands.spinUpShooterDistance(commands.hubDistance()));
    Trigger operatorShoot = operator.rightTrigger(TRIGGER_THRESHOLD);
    operatorShoot.and(operator.dpadUp().negate()).toggleOnTrue(commands.zoneBasedShooter());
    operatorShoot.and(operator.dpadUp()).toggleOnTrue(commands.spinUpShooterHub());
    operator.faceUp().whileTrue(commands.reverseIndexer());
    operator.faceLeft().whileTrue(commands.outtakeRollers());
    operator.dpadRight().whileTrue(commands.setShooterVoltage(() -> ShooterConstants.KS + 1));
  }

  static void bindAutoMode(Robot robot) {
    CommandGamepad driver = robot.driverController;
    RobotCommands commands = robot.commands;

    Trigger raiseIntake = driver.leftBumper().and(robot.intake::isDeployed);
    Trigger lowerIntake = driver.leftBumper().and(() -> !robot.intake.isDeployed());
    raiseIntake.and(() -> !robot.shooter.isAtSetpoint()).toggleOnTrue(commands.stow());
    raiseIntake
        .and(robot.shooter::isAtSetpoint)
        .toggleOnTrue(commands.slowlyBringInIntakeWithoutRollers());
    lowerIntake.toggleOnTrue(commands.extendIntake());

    driver.rightBumper().toggleOnTrue(commands.driveToHub());
  }

  static void bindManualMode(Robot robot) {
    CommandGamepad driver = robot.driverController;
    RobotCommands commands = robot.commands;

    driver
        .leftBumper()
        .whileTrue(commands.runIntakeExtendVolts(() -> -IntakeConstants.MANUAL_EXTEND_VOLTS));
    driver.leftBumper().onFalse(commands.stopExtend());
    driver
        .rightBumper()
        .whileTrue(commands.runIntakeExtendVolts(() -> IntakeConstants.MANUAL_EXTEND_VOLTS));
    driver.rightBumper().onFalse(commands.stopExtend());

    driver.faceDown().onTrue(commands.resetExtendPosition());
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
