package first.robot.mechanisms.magiccarpet;

import first.robot.Schematic;
import first.robot.util.tunable.Tunable;
import org.wpilib.hardware.bus.CANPort;

@Tunable
public final class MagicCarpetConstants {
  public static final CANPort CAN_PORT = Schematic.CAN_PORT;

  public static final boolean MOTOR_INVERTED = false;
  public static final int CURRENT_LIMIT = 20;

  public static double BELT_SPEED = 0.8;

  private MagicCarpetConstants() {}
}
