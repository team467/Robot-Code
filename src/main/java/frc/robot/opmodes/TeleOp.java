package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop(group = "TeleOp", name = "Primary TeleOp")
public class TeleOp implements OpMode {

  CommandGamepad driverController = new CommandGamepad(0);
  CommandGamepad operatorController = new CommandGamepad(1);

  public TeleOp(Robot r) {
    var shoot = driverController.faceLeft();
    var intake = driverController.rightTrigger(0.1);

    shoot.and(intake.negate()).whileTrue(r.shoot());
    intake.and(shoot.negate()).whileTrue(r.intake());
    shoot.and(intake).whileTrue(r.intakeAndShoot());

    operatorController.faceLeft().whileTrue(r.outtake());

    operatorController.dpadDown().whileTrue(r.shootManual());

    operatorController.dpadDown().and(driverController.rightBumper()).whileTrue(r.retractIntake());

    operatorController
        .dpadDown()
        .negate()
        .and(driverController.rightBumper())
        .onTrue(r.driveToHub());
  }
}
