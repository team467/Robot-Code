package frc.robot.subsystems.magicCarpet;

import frc.lib.mechanisms.flywheels.SparkFlywheel;
import frc.lib.utils.TunableWatcher;
import frc.robot.Schematic;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.bus.CANPort;

@Logged
public class MagicCarpet extends SparkFlywheel {

  public MagicCarpet() {
    super(
        "Magic Carpet",
        CANPort.CAN_D0,
        Schematic.magicCarpetCanId,
        MagicCarpetConstants.MOTOR_INVERTED,
        MagicCarpetConstants.BELT_VOLTS,
        MagicCarpetConstants.CURRENT_LIMIT);

    TunableWatcher.registerTunableWatcher(
        MagicCarpetConstants.class,
        () ->
            reconfigure(
                MagicCarpetConstants.MOTOR_INVERTED,
                MagicCarpetConstants.BELT_VOLTS,
                MagicCarpetConstants.CURRENT_LIMIT));
  }
}
