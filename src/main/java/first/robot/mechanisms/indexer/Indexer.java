package first.robot.mechanisms.indexer;

import static first.robot.mechanisms.indexer.IndexerConstants.FEEDUP_VOLT;

import first.robot.mechanisms.indexer.IndexerIO.IndexerIOOutputMode;
import first.robot.mechanisms.indexer.IndexerIO.IndexerIOOutputs;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

public class Indexer implements Mechanism {
  private record StateRequest(IndexerIOOutputMode mode, double targetVolts) {}

  private final IndexerIO io;
  private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
  private final IndexerIOOutputs outputs = new IndexerIOOutputs();

  private StateRequest requestedState = new StateRequest(IndexerIOOutputMode.STOP, 0.0);

  public Indexer(IndexerIO io) {
    this.io = io;
    Scheduler.getDefault().addPeriodic(this::updateInputs);
  }

  private void write(StateRequest request) {
    requestedState = request;
  }

  private void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs("Index", inputs);
  }

  public void applyOutputs() {
    outputs.mode = requestedState.mode();
    outputs.targetVolts = requestedState.targetVolts();
    io.applyOutputs(outputs);
  }

  // Actions

  public void feed() {
    write(new StateRequest(IndexerIOOutputMode.VOLTAGE, FEEDUP_VOLT));
  }

  public void reverse() {
    write(new StateRequest(IndexerIOOutputMode.VOLTAGE, -FEEDUP_VOLT));
  }

  public void stop() {
    write(new StateRequest(IndexerIOOutputMode.STOP, 0.0));
  }

  // State

  public double getVoltage() {
    return inputs.feedUpVolts;
  }

  @AutoLogOutput(key = "Indexer/Running")
  public boolean isRunning() {
    return inputs.feedUpVolts > 0;
  }
}
