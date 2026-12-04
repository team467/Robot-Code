package first.robot.mechanisms.shooter;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface ShooterIO extends StateIO<ShooterIO.ShooterIOInputs, ShooterIO.ShooterRequest> {
  @AutoLog
  public static class ShooterIOInputs {
    public boolean connected = false;

    public double topLeftMotorVelocityRadPerSec;
    public double topLeftMotorAppliedVolts;
    public double topLeftMotorCurrentAmps;

    public double topRightMotorVelocityRadPerSec;
    public double topRightMotorAppliedVolts;
    public double topRightMotorCurrentAmps;

    public double bottomLeftMotorVelocityRadPerSec;
    public double bottomLeftMotorAppliedVolts;
    public double bottomLeftMotorCurrentAmps;

    public double bottomRightMotorVelocityRadPerSec;
    public double bottomRightMotorAppliedVolts;
    public double bottomRightMotorCurrentAmps;

    public double totalAmps;

    public double busVoltage = 12.0;

    public double shooterWheelVelocityRadPerSec;
    public double shooterWheelPosition;
  }

  public static enum ShooterIOOutputMode {
    VOLTAGE,
    VELOCITY,
    STOP
  }

  public record ShooterRequest(
      ShooterIOOutputMode mode, double targetVolts, double targetVelocityRadPerSec) {
    public static final ShooterRequest STOP =
        new ShooterRequest(ShooterIOOutputMode.STOP, 0.0, 0.0);

    public static ShooterRequest volts(double volts) {
      return new ShooterRequest(ShooterIOOutputMode.VOLTAGE, volts, 0.0);
    }

    public static ShooterRequest velocity(double radPerSec) {
      return new ShooterRequest(ShooterIOOutputMode.VELOCITY, 0.0, radPerSec);
    }
  }

  public static double feedforwardVolts(double velocityRadPerSec) {
    double volts =
        ShooterConstants.FF_SCALAR
            * (ShooterConstants.KS * Math.signum(velocityRadPerSec)
                + ShooterConstants.KV * velocityRadPerSec);
    return Math.clamp(volts, -ShooterConstants.MAX_VOLTAGE, ShooterConstants.MAX_VOLTAGE);
  }
}
