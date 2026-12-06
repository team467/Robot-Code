package first.robot.mechanisms.indexer;

import static first.robot.commands.CommandHelpers.*;

import org.wpilib.command3.Command;

public class IndexerCommands {
  private final Indexer indexer;

  public IndexerCommands(Indexer indexer) {
    this.indexer = indexer;
  }

  public Command idle() {
    return indexer
        .run(
            coroutine -> {
              indexer.stop();
              coroutine.park();
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Indexer.Idle");
  }

  public Command run() {
    return hold(indexer, "Indexer.Run", indexer::feed);
  }

  public Command reverse() {
    return hold(indexer, "Indexer.Reverse", indexer::reverse);
  }

  public Command stop() {
    return indexer
        .run(
            coroutine -> {
              indexer.stop();
              coroutine.park();
            })
        .named("Indexer.Stop");
  }
}
