package first.robot.mechanisms.indexer;

import first.robot.Schematic;
import first.robot.util.tunable.Tunable;
import org.wpilib.hardware.bus.CANPort;

@Tunable
public final class IndexerConstants {
  public static final CANPort CAN_PORT = Schematic.CAN_PORT;

  public static final boolean FEEDUP_INVERTED = false;
  public static final int FEEDUP_CURRENT_LIMIT = 30;
  public static final double VOLTAGE_COMPENSATION = 12;

  public static double FEEDUP_VOLTS = 12;

  private IndexerConstants() {}
}
