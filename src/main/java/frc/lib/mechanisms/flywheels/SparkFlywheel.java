package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.lib.SubsystemBase;
import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

@Logged
public class SparkFlywheel extends SubsystemBase {

  private final SparkMax spark;
  private final String name;
  private Voltage runVolts;

  public SparkFlywheel(
      String name,
      CANPort canPort,
      int port,
      boolean invert,
      Voltage voltage,
      Current currentLimit) {
    this.name = name;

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

  public Command run() {
    return runRepeatedly(() -> spark.setVoltage(runVolts.in(Volts))).named(name + " Run");
  }

  public Command reverse() {
    return run(_ -> spark.setVoltage(-runVolts.in(Volts))).named(name + " Reverse");
  }

  public Command stop() {
    return run(_ -> spark.setVoltage(Volts.zero())).named(name + "Stop");
  }
}
