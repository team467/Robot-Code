package first.robot.util.tunable;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;

public final class TunableWatchdog {
  private static final int RETRY_LOOPS = 50;

  private static final class Watch {
    final String name;
    final Supplier<double[]> values;
    final BooleanSupplier apply;
    double[] applied;
    boolean pending = false;
    int loopsUntilRetry = 0;

    Watch(String name, Supplier<double[]> values, BooleanSupplier apply) {
      this.name = name;
      this.values = values;
      this.apply = apply;
      this.applied = values.get();
    }
  }

  private static final List<Watch> watches = new ArrayList<>();
  private static int pendingCount = 0;

  private TunableWatchdog() {}

  public static void watch(String name, Supplier<double[]> values, BooleanSupplier apply) {
    watches.add(new Watch(name, values, apply));
  }

  public static void watch(String name, Supplier<double[]> values, Runnable apply) {
    watch(
        name,
        values,
        () -> {
          apply.run();
          return true;
        });
  }

  static void update(boolean tunableChanged) {
    if (!tunableChanged && pendingCount == 0) {
      return;
    }
    for (Watch watch : watches) {
      if (tunableChanged && !watch.pending && !Arrays.equals(watch.values.get(), watch.applied)) {
        watch.pending = true;
        watch.loopsUntilRetry = 0;
        pendingCount++;
      }
      if (watch.pending) {
        apply(watch);
      }
    }
  }

  private static void apply(Watch watch) {
    if (watch.loopsUntilRetry > 0) {
      watch.loopsUntilRetry--;
      return;
    }
    double[] current = watch.values.get();
    if (Arrays.equals(current, watch.applied) || watch.apply.getAsBoolean()) {
      watch.applied = current;
      watch.pending = false;
      pendingCount--;
    } else {
      watch.loopsUntilRetry = RETRY_LOOPS;
      DriverStationErrors.reportWarning(
          watch.name + " did not accept the new values; trying again", false);
    }
  }
}
