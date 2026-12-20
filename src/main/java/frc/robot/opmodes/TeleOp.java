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
    driverController.faceLeft().onTrue(r.shoot());

    driverController.rightTrigger(0.1).onTrue(r.intake());

    operatorController.faceLeft().onTrue(r.outtake());

    operatorController.dpadDown().onTrue(r.shootManual());

    operatorController.dpadDown().and(driverController.rightBumper()).onTrue(r.retractIntake());

    operatorController
        .dpadDown()
        .negate()
        .and(driverController.rightBumper())
        .onTrue(r.driveToHub());
  }
}
