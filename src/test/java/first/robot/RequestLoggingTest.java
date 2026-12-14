package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import first.robot.example.Example;
import first.robot.example.ExampleIO;
import first.robot.example.ExampleIO.ExampleRequest;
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
  private static final String KEY = "RealOutputs/Example/Request";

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
    Example example =
        new Example(
            new ExampleIO() {
              @Override
              public void applyOutputs(ExampleRequest request) {
                ioCalls[0]++;
              }
            });

    ExampleRequest[] logged = new ExampleRequest[3];
    for (int i = 0; i < 3; i++) {
      Logger.AdvancedHooks.invokePeriodicBeforeUser();
      if (i < 2) {
        example.run();
      } else {
        example.stop();
      }
      example.applyOutputs();
      Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
      LogTable table = nextTableWith(tables);
      logged[i] = table.get(KEY, ExampleRequest.STOP);
    }
    Logger.end();

    assertEquals(3, ioCalls[0], "the IO gets the request every loop");
    assertEquals(logged[0], logged[1], "the unchanged request is still in the log");
    assertEquals(ExampleIO.ExampleMode.VOLTAGE, logged[1].mode());
    assertEquals(ExampleRequest.STOP, logged[2]);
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
