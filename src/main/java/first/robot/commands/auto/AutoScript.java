package first.robot.commands.auto;

import static org.wpilib.units.Units.Seconds;

import java.util.ArrayDeque;
import java.util.Arrays;
import java.util.Queue;
import java.util.function.Consumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

public class AutoScript {
  private final Coroutine coroutine;
  private final Queue<Command> toStart;

  AutoScript(Coroutine coroutine) {
    this.coroutine = coroutine;
    this.toStart = new ArrayDeque<>();
    coroutine.fork(
        Command.noRequirements(
                keeper -> {
                  while (true) {
                    for (Command next = toStart.poll(); next != null; next = toStart.poll()) {
                      keeper.fork(next);
                    }
                    keeper.yield();
                  }
                })
            .named("Auto.Started"));
  }

  private AutoScript(Coroutine coroutine, Queue<Command> toStart) {
    this.coroutine = coroutine;
    this.toStart = toStart;
  }

  public Command step(String name, Consumer<AutoScript> timeline) {
    return Command.noRequirements(
            stepCoroutine -> timeline.accept(new AutoScript(stepCoroutine, toStart)))
        .named("Auto." + name);
  }

  public void run(Command command) {
    coroutine.await(command);
  }

  public void run(Command command, double seconds) {
    coroutine.await(timed(command, seconds));
  }

  public void runWhile(Command main, Command... alongside) {
    Command[] all = new Command[alongside.length + 1];
    all[0] = main;
    System.arraycopy(alongside, 0, all, 1, alongside.length);
    coroutine.awaitAny(all);
  }

  public void runWhile(Command main, double seconds, Command... alongside) {
    runWhile(timed(main, seconds), alongside);
  }

  public void start(Command... commands) {
    toStart.addAll(Arrays.asList(commands));
  }

  public void pause(double seconds) {
    coroutine.wait(Seconds.of(seconds));
  }

  public void nextLoop() {
    coroutine.yield();
  }

  public void hold() {
    coroutine.park();
  }

  private static Command timed(Command command, double seconds) {
    return command.withTimeout(Seconds.of(seconds));
  }
}
