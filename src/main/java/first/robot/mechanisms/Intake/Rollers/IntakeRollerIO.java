package first.robot.mechanisms.intake.rollers;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface IntakeRollerIO
    extends StateIO<IntakeRollerIO.IntakeRollerIOInputs, IntakeRollerIO.IntakeRollerRequest> {
  @AutoLog
  public static class IntakeRollerIOInputs {
    public boolean connected = true;

    public double position = 0.0;
    public double velocity = 0.0;

    public double appliedVolts = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double statorCurrentAmps = 0.0;
    public double temperatureCelsius = 0.0;
  }

  public static enum RollerIOOutputMode {
    VOLTAGE,
    STOP
  }

  public record IntakeRollerRequest(RollerIOOutputMode mode, double targetVolts) {
    public static final IntakeRollerRequest STOP =
        new IntakeRollerRequest(RollerIOOutputMode.STOP, 0.0);

    public static IntakeRollerRequest volts(double volts) {
      return new IntakeRollerRequest(RollerIOOutputMode.VOLTAGE, volts);
    }
  }
}
