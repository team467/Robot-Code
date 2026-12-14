package first.robot.example;

import first.robot.mechanisms.framework.StateIO;
import org.littletonrobotics.junction.AutoLog;

public interface ExampleIO extends StateIO<ExampleIO.ExampleIOInputs, ExampleIO.ExampleRequest> {
  @AutoLog
  public static class ExampleIOInputs {
    public boolean connected = false;
    public double position = 0.0;
    public double velocity = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  public static enum ExampleMode {
    POSITION,
    VOLTAGE,
    STOP
  }

  public record ExampleRequest(ExampleMode mode, double targetPosition, double targetVolts) {
    public static final ExampleRequest STOP = new ExampleRequest(ExampleMode.STOP, 0.0, 0.0);

    public static ExampleRequest volts(double volts) {
      return new ExampleRequest(ExampleMode.VOLTAGE, 0.0, volts);
    }

    public static ExampleRequest position(double position) {
      return new ExampleRequest(ExampleMode.POSITION, position, 0.0);
    }
  }

  class Sim implements ExampleIO {
    private static final double DT = 0.02;
    private static final double MAX_SPEED = 10.0;

    private double position = 0.0;
    private double velocity = 0.0;
    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(ExampleIOInputs inputs) {
      inputs.connected = true;
      inputs.position = position;
      inputs.velocity = velocity;
      inputs.appliedVolts = appliedVolts;
      inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
    }

    @Override
    public void applyOutputs(ExampleRequest request) {
      switch (request.mode()) {
        case POSITION -> {
          double error = request.targetPosition() - position;
          velocity = Math.clamp(error / DT, -MAX_SPEED, MAX_SPEED);
          appliedVolts = velocity / MAX_SPEED * 12.0;
        }
        case VOLTAGE -> {
          appliedVolts = Math.clamp(request.targetVolts(), -12.0, 12.0);
          velocity = appliedVolts / 12.0 * MAX_SPEED;
        }
        case STOP -> {
          appliedVolts = 0.0;
          velocity = 0.0;
        }
      }
      position += velocity * DT;
    }
  }
}
