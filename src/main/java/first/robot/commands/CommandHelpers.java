package first.robot.commands;

import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.framework.RequestedState;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.Timer;
import org.wpilib.units.measure.Time;

public final class CommandHelpers {
  private CommandHelpers() {}

  public static void repeat(Coroutine coroutine, Runnable action) {
    while (true) {
      action.run();
      coroutine.yield();
    }
  }

  public static Command run(Mechanism mechanism, String name, Runnable request) {
    return mechanism.run(coroutine -> repeat(coroutine, request)).named(name);
  }

  public static Command run(Mechanism mechanism, String name, Runnable request, Runnable onCancel) {
    return mechanism
        .run(coroutine -> repeat(coroutine, request))
        .whenCanceled(onCancel)
        .named(name);
  }

  public static <M extends Mechanism & RequestedState> Command goTo(
      M mechanism, String name, Runnable request) {
    return mechanism.run(coroutine -> reach(coroutine, mechanism, request)).named(name);
  }

  public static void reach(Coroutine coroutine, RequestedState mechanism, Runnable request) {
    do {
      request.run();
      coroutine.yield();
    } while (!mechanism.atRequestedState());
  }

  public static boolean reach(
      Coroutine coroutine, RequestedState mechanism, Runnable request, Time timeout) {
    Timer timer = new Timer();
    timer.start();
    do {
      request.run();
      coroutine.yield();
    } while (!mechanism.atRequestedState() && !timer.hasElapsed(timeout.in(Seconds)));
    return mechanism.atRequestedState();
  }

  public static void warnTimedOut(String what) {
    DriverStationErrors.reportWarning(what + " gave up waiting", false);
  }

  public static void reachOnce(Coroutine coroutine, RequestedState mechanism, Runnable request) {
    request.run();
    coroutine.waitUntil(mechanism::atRequestedState);
  }
}
