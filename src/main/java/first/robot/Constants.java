package first.robot;

import org.wpilib.framework.RobotBase;

public final class Constants {
  public static final Mode SIM_MODE = Mode.SIM;
  public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

  public static final boolean TUNING_MODE = true;

  public static final boolean TANK_DRIVE = false;

  public static final double LOOP_PERIOD_SECONDS = 0.02;

  private static final RobotType robot = RobotType.ROBOT_2026_COMP;

  public static RobotType getRobot() {
    return robot;
  }

  public static enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  public static enum RobotType {
    ROBOT_2025_COMP,
    ROBOT_2026_COMP,
    ROBOT_BRIEFCASE
  }

  private Constants() {}
}
