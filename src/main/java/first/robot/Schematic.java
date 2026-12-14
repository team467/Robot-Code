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
  public static final int ELEVATOR_2_CAN_ID = forRobot(0, 0, 0);
  public static final int ELEVATOR_1_CAN_ID = forRobot(0, 0, 0);
  public static final int TANK_LEFT_1_CAN_ID = forRobot(0, 0, 0);
  public static final int TANK_LEFT_2_CAN_ID = forRobot(0, 0, 0);
  public static final int TANK_RIGHT_1_CAN_ID = forRobot(0, 0, 0);
  public static final int TANK_RIGHT_2_CAN_ID = forRobot(0, 0, 0);
  public static final int EFFECTOR_CAN_ID = forRobot(0, 0, 0);
  public static final int INTAKE_CAN_ID = forRobot(14, 0, 0);
  public static final int ROLLERS_CAN_ID = forRobot(23, 0, 0);
  public static final int FLOOR_CAN_ID = forRobot(15, 0, 0);
  public static final int INTAKE_LIMIT_SWICH_DIO = forRobot(0, 0, 0);
  public static final int LED_PORT = forRobot(5, 5, 5);
  public static final int SHOOTER_1_CAN_ID = forRobot(35, 0, 1);
  public static final int SHOOTER_2_CAN_ID = forRobot(33, 0, 8);
  public static final int SHOOTER_3_CAN_ID = forRobot(34, 0, 7);
  public static final int SHOOTER_4_CAN_ID = forRobot(36, 0, 2);

  private static int forRobot(int comp2026, int comp2025, int briefcase) {
    return switch (Constants.getRobot()) {
      case ROBOT_2026_COMP -> comp2026;
      case ROBOT_2025_COMP -> comp2025;
      case ROBOT_BRIEFCASE -> briefcase;
    };
  }

  private Schematic() {}
}
