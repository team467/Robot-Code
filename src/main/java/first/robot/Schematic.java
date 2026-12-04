package first.robot;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

public final class Schematic {
  public static final CANPort CAN_PORT = CANPort.CAN_S0;
  public static final CANBus CAN_BUS = new CANBus();

  public static final int PIGEON_CAN_ID = forRobot(17);

  public static final int FRONT_LEFT_DRIVE_CAN_ID = forRobot(5);
  public static final int FRONT_RIGHT_DRIVE_CAN_ID = forRobot(3);
  public static final int BACK_LEFT_DRIVE_CAN_ID = forRobot(7);
  public static final int BACK_RIGHT_DRIVE_CAN_ID = forRobot(1);

  public static final int FRONT_LEFT_TURN_CAN_ID = forRobot(6);
  public static final int FRONT_RIGHT_TURN_CAN_ID = forRobot(4);
  public static final int BACK_LEFT_TURN_CAN_ID = forRobot(8);
  public static final int BACK_RIGHT_TURN_CAN_ID = forRobot(2);

  public static final int FRONT_LEFT_ABSOLUTE_ENCODER_CAN_ID = forRobot(20);
  public static final int FRONT_RIGHT_ABSOLUTE_ENCODER_CAN_ID = forRobot(19);
  public static final int BACK_LEFT_ABSOLUTE_ENCODER_CAN_ID = forRobot(21);
  public static final int BACK_RIGHT_ABSOLUTE_ENCODER_CAN_ID = forRobot(18);

  public static final int SHOOTER_TOP_LEFT_MOTOR_CAN_ID = forRobot(33);
  public static final int SHOOTER_TOP_RIGHT_MOTOR_CAN_ID = forRobot(35);
  public static final int SHOOTER_BOTTOM_LEFT_MOTOR_CAN_ID = forRobot(34);
  public static final int SHOOTER_BOTTOM_RIGHT_MOTOR_CAN_ID = forRobot(36);

  public static final int MAGIC_CARPET_CAN_ID = forRobot(15);
  public static final int INDEXER_FEEDUP_CAN_ID = forRobot(9);
  public static final int INTAKE_MOTOR_CAN_ID = forRobot(23);
  public static final int INTAKE_EXTEND_CAN_ID = forRobot(14);

  private static int forRobot(int comp2027) {
    return comp2027;
  }

  private Schematic() {}
}
