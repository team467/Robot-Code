package frc.robot.subsystems.indexer;

import static frc.robot.subsystems.indexer.IndexerConstants.CURRENT_LIMIT;
import static frc.robot.subsystems.indexer.IndexerConstants.FEEDUP_VOLT;
import static frc.robot.subsystems.indexer.IndexerConstants.MOTOR_INVERTED;

import frc.lib.mechanisms.flywheels.SparkFlywheel;
import frc.lib.utils.TunableWatcher;
import frc.robot.Schematic;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class Indexer extends SparkFlywheel {

  public Indexer() {
    super(
        "Indexer",
        CANPort.CAN_D0,
        Schematic.indexerFeedupCanId,
        MOTOR_INVERTED,
        FEEDUP_VOLT,
        CURRENT_LIMIT
    );

    TunableWatcher.registerTunableWatcher(
        IndexerConstants.class,
        () ->
            reconfigure(
                MOTOR_INVERTED,
                FEEDUP_VOLT,
                CURRENT_LIMIT));
  }
}
