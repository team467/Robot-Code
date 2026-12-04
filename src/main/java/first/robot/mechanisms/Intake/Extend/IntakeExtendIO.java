package first.robot.mechanisms.intake.extend;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface IntakeExtendIO
    extends StateIO<IntakeExtendIO.IntakeExtendIOInputs, IntakeExtendIO.IntakeExtendRequest> {
  @AutoLog
  public static class IntakeExtendIOInputs {
    public boolean connected = true;

    public double position = 0.0;
    public double velocity = 0.0;

    public double appliedVolts = 0.0;
    public double outputCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;

    public boolean limitSwitchPressed = false;
  }

  public static enum ExtendIOOutputMode {
    POSITION,
    VOLTAGE,
    STOP
  }

  public record IntakeExtendRequest(
      ExtendIOOutputMode mode, double targetPosition, double targetVolts) {
    public static final IntakeExtendRequest STOP =
        new IntakeExtendRequest(ExtendIOOutputMode.STOP, 0.0, 0.0);

    public static IntakeExtendRequest position(double position) {
      return new IntakeExtendRequest(ExtendIOOutputMode.POSITION, position, 0.0);
    }

    public static IntakeExtendRequest volts(double volts) {
      return new IntakeExtendRequest(ExtendIOOutputMode.VOLTAGE, 0.0, volts);
    }
  }

  public default void resetPosition() {}
}
