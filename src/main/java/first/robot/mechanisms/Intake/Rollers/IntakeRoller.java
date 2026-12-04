package first.robot.mechanisms.intake.rollers;

import first.robot.mechanisms.framework.StateComponent;
import first.robot.mechanisms.intake.IntakeConstants;
import first.robot.mechanisms.intake.rollers.IntakeRollerIO.IntakeRollerRequest;
import first.robot.mechanisms.intake.rollers.IntakeRollerIO.RollerIOOutputMode;

public class IntakeRoller
    extends StateComponent<IntakeRollerIOInputsAutoLogged, IntakeRollerRequest> {
  public IntakeRoller(IntakeRollerIO io) {
    super("Intake/Roller", io, new IntakeRollerIOInputsAutoLogged(), IntakeRollerRequest.STOP);
  }

  public void intake() {
    write(IntakeRollerRequest.volts(IntakeConstants.ROLLER_INTAKE_VOLTS));
  }

  public void outtake() {
    write(IntakeRollerRequest.volts(IntakeConstants.ROLLER_OUTTAKE_VOLTS));
  }

  public void stop() {
    write(IntakeRollerRequest.STOP);
  }

  public boolean isIntaking() {
    IntakeRollerRequest request = requestedState();
    return request.mode() == RollerIOOutputMode.VOLTAGE && request.targetVolts() > 0;
  }
}
