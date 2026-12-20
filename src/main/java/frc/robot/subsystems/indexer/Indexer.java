package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.FEEDUP_VOLT;
import static org.wpilib.units.Units.Amps;

import frc.lib.mechanisms.flywheels.SparkFlywheel;
import frc.robot.Schematic;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class Indexer extends SparkFlywheel {

  public Indexer() {
    super("Indexer", CANPort.CAN_D0, Schematic.indexerFeedupCanId, false, FEEDUP_VOLT, Amps.of(12));
  }
}
