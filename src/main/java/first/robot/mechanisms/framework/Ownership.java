package first.robot.mechanisms.framework;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.WeakHashMap;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;

public final class Ownership {
  private static final boolean ENABLED = !RobotBase.isReal();
  private static final Map<Mechanism, Set<Command>> parentsOfOwners = new WeakHashMap<>();
  private static final Set<String> reported = new HashSet<>();
  private static final List<String> warnings = new ArrayList<>();

  private Ownership() {}

  public static void check(Mechanism owner) {
    if (!ENABLED || owner == null) {
      return;
    }
    Scheduler scheduler = Scheduler.getDefault();
    Command running = scheduler.currentCommand();
    if (running == null) {
      return;
    }
    Set<Command> parents =
        parentsOfOwners.computeIfAbsent(
            owner, key -> Collections.newSetFromMap(new WeakHashMap<>()));
    for (Command command = running; command != null; command = scheduler.getParentOf(command)) {
      if (command.requires(owner)) {
        for (Command parent = scheduler.getParentOf(command);
            parent != null;
            parent = scheduler.getParentOf(parent)) {
          parents.add(parent);
        }
        return;
      }
    }
    if (parents.contains(running)) {
      return;
    }
    String key = running.name() + " -> " + owner.getName();
    if (reported.add(key)) {
      String warning =
          "Command \""
              + running.name()
              + "\" sent a request to "
              + owner.getName()
              + " without requiring it";
      warnings.add(warning);
      DriverStationErrors.reportWarning(warning, false);
    }
  }

  public static List<String> warnings() {
    return List.copyOf(warnings);
  }
}
