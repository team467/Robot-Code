package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.indexer.IndexerIO;
import first.robot.mechanisms.indexer.IndexerIO.IndexerRequest;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;

class RequestLoggingTest {
  private static final String KEY = "RealOutputs/Indexer/Request";

  @Test
  void unchangedRequestStaysInTheLogAndStillReachesTheIO() throws Exception {
    HAL.initialize();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    BlockingQueue<LogTable> tables = new LinkedBlockingQueue<>();
    Logger.addDataReceiver(
        new LogDataReceiver() {
          @Override
          public void putTable(LogTable table) {
            tables.add(table);
          }
        });
    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.start();

    int[] ioCalls = {0};
    Indexer indexer =
        new Indexer(
            new IndexerIO() {
              @Override
              public void applyOutputs(IndexerRequest request) {
                ioCalls[0]++;
              }
            });

    IndexerRequest[] logged = new IndexerRequest[3];
    for (int i = 0; i < 3; i++) {
      Logger.AdvancedHooks.invokePeriodicBeforeUser();
      if (i < 2) {
        indexer.feed();
      } else {
        indexer.stop();
      }
      indexer.applyOutputs();
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
      LogTable table = nextTableWith(tables);
      logged[i] = table.get(KEY, IndexerRequest.STOP);
    }
    Logger.end();

    assertEquals(3, ioCalls[0], "the IO gets the request every loop");
    assertEquals(logged[0], logged[1], "the unchanged request is still in the log");
    assertEquals(IndexerIO.IndexerIOOutputMode.VOLTAGE, logged[1].mode());
    assertEquals(IndexerRequest.STOP, logged[2]);
  }

  private static LogTable nextTableWith(BlockingQueue<LogTable> tables) throws Exception {
    while (true) {
      LogTable table = tables.poll(2, TimeUnit.SECONDS);
      assertNotNull(table, "the logger sent no table");
      if (table.get(KEY) != null) {
        return table;
      }
    }
  }
}
