package first.robot.mechanisms.indexer;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface IndexerIO extends StateIO<IndexerIO.IndexerIOInputs, IndexerIO.IndexerRequest> {
  @AutoLog
  public static class IndexerIOInputs {
    public boolean connected = false;
    public double feedUpPercentOutput = 0.0;
    public double feedUpVolts = 0.0;
    public double feedUpAmps = 0.0;
  }

  public static enum IndexerIOOutputMode {
    VOLTAGE,
    STOP
  }

  public record IndexerRequest(IndexerIOOutputMode mode, double targetVolts) {
    public static final IndexerRequest STOP = new IndexerRequest(IndexerIOOutputMode.STOP, 0.0);

    public static IndexerRequest volts(double volts) {
      return new IndexerRequest(IndexerIOOutputMode.VOLTAGE, volts);
    }
  }
}
