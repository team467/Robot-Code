package first.robot.mechanisms.indexer;

import first.robot.mechanisms.framework.StateMechanism;
import first.robot.mechanisms.indexer.IndexerIO.IndexerRequest;
import org.littletonrobotics.junction.AutoLogOutput;

public class Indexer extends StateMechanism<IndexerIOInputsAutoLogged, IndexerRequest> {
  public Indexer(IndexerIO io) {
    super("Indexer", io, new IndexerIOInputsAutoLogged(), IndexerRequest.STOP);
  }

  public void feed() {
    write(IndexerRequest.volts(IndexerConstants.FEEDUP_VOLTS));
  }

  public void reverse() {
    write(IndexerRequest.volts(-IndexerConstants.FEEDUP_VOLTS));
  }

  public void stop() {
    write(IndexerRequest.STOP);
  }

  @AutoLogOutput(key = "Indexer/Running")
  public boolean isRunning() {
    return inputs.feedUpVolts > 0;
  }
}
