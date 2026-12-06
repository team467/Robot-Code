package first.robot.mechanisms.magiccarpet;

import static first.robot.commands.CommandHelpers.*;

import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;

public class MagicCarpetCommands {
  private final MagicCarpet magicCarpet;

  public MagicCarpetCommands(MagicCarpet magicCarpet) {
    this.magicCarpet = magicCarpet;
  }

  public Command runWhile(BooleanSupplier shouldRun) {
    return magicCarpet
        .run(
            coroutine ->
                repeat(
                    coroutine,
                    () -> {
                      if (shouldRun.getAsBoolean()) {
                        magicCarpet.runBelt();
                      } else {
                        magicCarpet.stop();
                      }
                    }))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("MagicCarpet.RunWhile");
  }
}
