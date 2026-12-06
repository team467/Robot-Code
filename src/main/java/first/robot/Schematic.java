package first.robot;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

public final class Schematic {
  public static final CANPort CAN_PORT = CANPort.CAN_S0;
  public static final CANBus CAN_BUS = new CANBus(CAN_PORT);

  public static final int PIGEON_CAN_ID = forRobot(17, 17, 0);

  public static final int FRONT_LEFT_DRIVE_CAN_ID = forRobot(5, 3, 0);
  public static final int FRONT_RIGHT_DRIVE_CAN_ID = forRobot(3, 7, 0);
  public static final int BACK_LEFT_DRIVE_CAN_ID = forRobot(7, 5, 0);
  public static final int BACK_RIGHT_DRIVE_CAN_ID = forRobot(1, 1, 0);

  public static final int FRONT_LEFT_TURN_CAN_ID = forRobot(6, 4, 0);
  public static final int FRONT_RIGHT_TURN_CAN_ID = forRobot(4, 8, 0);
  public static final int BACK_LEFT_TURN_CAN_ID = forRobot(8, 6, 0);
  public static final int BACK_RIGHT_TURN_CAN_ID = forRobot(2, 2, 0);

  public static final int FRONT_LEFT_ABSOLUTE_ENCODER_CAN_ID = forRobot(20, 19, 0);
  public static final int FRONT_RIGHT_ABSOLUTE_ENCODER_CAN_ID = forRobot(19, 21, 0);
  public static final int BACK_LEFT_ABSOLUTE_ENCODER_CAN_ID = forRobot(21, 20, 0);
  public static final int BACK_RIGHT_ABSOLUTE_ENCODER_CAN_ID = forRobot(18, 18, 0);

  public static final int SHOOTER_TOP_LEFT_MOTOR_CAN_ID = forRobot(33, 0, 8);
  public static final int SHOOTER_TOP_RIGHT_MOTOR_CAN_ID = forRobot(35, 0, 1);
  public static final int SHOOTER_BOTTOM_LEFT_MOTOR_CAN_ID = forRobot(34, 0, 7);
  public static final int SHOOTER_BOTTOM_RIGHT_MOTOR_CAN_ID = forRobot(36, 0, 2);

  public static final int MAGIC_CARPET_CAN_ID = forRobot(15, 0, 0);
  public static final int INDEXER_FEEDUP_CAN_ID = forRobot(9, 0, 0);
  public static final int INTAKE_MOTOR_CAN_ID = forRobot(23, 0, 0);
  public static final int INTAKE_EXTEND_CAN_ID = forRobot(14, 0, 0);

  private static int forRobot(int comp2026, int comp2025, int briefcase) {
    return switch (Constants.getRobot()) {
      case ROBOT_2026_COMP -> comp2026;
      case ROBOT_2025_COMP -> comp2025;
      case ROBOT_BRIEFCASE -> briefcase;
    };
  }

  private Schematic() {}
}
