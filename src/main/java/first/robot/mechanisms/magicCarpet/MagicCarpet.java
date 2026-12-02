package first.robot.mechanisms.magicCarpet;

import first.robot.mechanisms.magicCarpet.MagicCarpetIO.MagicCarpetIOOutputMode;
import first.robot.mechanisms.magicCarpet.MagicCarpetIO.MagicCarpetIOOutputs;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

public class MagicCarpet implements Mechanism {
  private record StateRequest(MagicCarpetIOOutputMode mode, double targetSpeed, double targetVolts) {}

  private final MagicCarpetIO io;
  private final MagicCarpetIOInputsAutoLogged inputs = new MagicCarpetIOInputsAutoLogged();
  private final MagicCarpetIOOutputs outputs = new MagicCarpetIOOutputs();

  private StateRequest requestedState = new StateRequest(MagicCarpetIOOutputMode.STOP, 0.0, 0.0);

  public MagicCarpet(MagicCarpetIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void write(StateRequest request) {
    requestedState = request;
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("MagicCarpet", inputs);
  }

  public void applyOutputs() {
    outputs.mode = requestedState.mode();
    outputs.targetSpeed = requestedState.targetSpeed();
    outputs.targetVolts = requestedState.targetVolts();
    io.applyOutputs(outputs);
  }

  // Actions

  public void runBelt() {
    write(
        new StateRequest(MagicCarpetIOOutputMode.DUTY_CYCLE, MagicCarpetConstants.BELT_SPEED, 0.0));
  }

  public void setVoltage(double volts) {
    write(new StateRequest(MagicCarpetIOOutputMode.VOLTAGE, 0.0, volts));
  }

  public void stop() {
    write(new StateRequest(MagicCarpetIOOutputMode.STOP, 0.0, 0.0));
  }
}
