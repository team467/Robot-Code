package first.robot.mechanisms.magiccarpet;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface MagicCarpetIO
    extends StateIO<MagicCarpetIO.MagicCarpetIOInputs, MagicCarpetIO.MagicCarpetRequest> {
  @AutoLog
  public static class MagicCarpetIOInputs {
    public boolean connected = false;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double motorVelocity = 0.0;
  }

  public static enum MagicCarpetIOOutputMode {
    DUTY_CYCLE,
    VOLTAGE,
    STOP
  }

  public record MagicCarpetRequest(
      MagicCarpetIOOutputMode mode, double targetSpeed, double targetVolts) {
    public static final MagicCarpetRequest STOP =
        new MagicCarpetRequest(MagicCarpetIOOutputMode.STOP, 0.0, 0.0);

    public static MagicCarpetRequest dutyCycle(double speed) {
      return new MagicCarpetRequest(MagicCarpetIOOutputMode.DUTY_CYCLE, speed, 0.0);
    }

    public static MagicCarpetRequest volts(double volts) {
      return new MagicCarpetRequest(MagicCarpetIOOutputMode.VOLTAGE, 0.0, volts);
    }
  }
}
