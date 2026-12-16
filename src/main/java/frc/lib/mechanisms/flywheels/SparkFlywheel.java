package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

@Logged
public class SparkFlywheel implements ReversibleFlywheel, Mechanism {

  private final SparkMax spark;
  private Voltage runVolts;

  public SparkFlywheel(
      CANPort canPort, int port, boolean invert, Voltage voltage, Current currentLimit) {
    spark = new SparkMax(canPort, port, MotorType.kBrushless);

    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(invert)
        .voltageCompensation(12)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit((int) currentLimit.in(Amps));

    spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    runVolts = voltage;
  }

  public void simulate(double j, double gearRatio) {
    new SparkFlywheelSim(spark, j, gearRatio, 1);
  }

  public void reconfigure(boolean invert, Voltage voltage, Current currentLimit) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .inverted(invert)
        .voltageCompensation(12)
        .idleMode(IdleMode.kCoast)
        .smartCurrentLimit((int) currentLimit.in(Amps));

    spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    runVolts = voltage;
  }

  @Override
  public void run() {
    spark.setVoltage(runVolts.in(Volts));
  }

  @Override
  public void reverse() {
    spark.setVoltage(-runVolts.in(Volts));
  }

  @Override
  public void stop() {
    spark.setVoltage(Volts.zero());
  }
}
