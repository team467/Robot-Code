package first.robot.mechanisms.Intake.Rollers;

import first.robot.mechanisms.Intake.Rollers.IntakeRollerIO.IntakeRollerIOOutputs;
import first.robot.mechanisms.Intake.Rollers.IntakeRollerIO.RollerIOOutputMode;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;

public class IntakeRoller {
  private static final double INTAKE_VOLTS = 6.0;
  private static final double OUTTAKE_VOLTS = -6.0;

  private record StateRequest(RollerIOOutputMode mode, double targetVolts) {}

  private final IntakeRollerIO io;
  private final IntakeRollerIOInputsAutoLogged inputs = new IntakeRollerIOInputsAutoLogged();
  private final IntakeRollerIOOutputs outputs = new IntakeRollerIOOutputs();

  private StateRequest requestedState = new StateRequest(RollerIOOutputMode.STOP, 0.0);

  public IntakeRoller(IntakeRollerIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void write(StateRequest request) {
    requestedState = request;
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("IntakeRoller", inputs);
  }

  public void applyOutputs() {
    outputs.mode = requestedState.mode();
    outputs.targetVolts = requestedState.targetVolts();
    io.applyOutputs(outputs);
  }

  // Actions

  public void intake() {
    write(new StateRequest(RollerIOOutputMode.VOLTAGE, INTAKE_VOLTS));
  }

  public void outtake() {
    write(new StateRequest(RollerIOOutputMode.VOLTAGE, OUTTAKE_VOLTS));
  }

  public void stop() {
    write(new StateRequest(RollerIOOutputMode.STOP, 0.0));
  }

  // State

  public boolean isIntaking() {
    return requestedState.mode() == RollerIOOutputMode.VOLTAGE && requestedState.targetVolts() > 0;
  }
}
