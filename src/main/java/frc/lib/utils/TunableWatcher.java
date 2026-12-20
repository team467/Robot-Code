package frc.lib.utils;

import io.github.classgraph.ClassGraph;
import io.github.classgraph.ClassInfo;
import io.github.classgraph.FieldInfo;
import io.github.classgraph.ScanResult;
import java.lang.invoke.MethodHandle;
import java.lang.invoke.MethodHandles;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkInput;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.Units;

/**
 * Finds every {@link Tunable} field (or every field in a {@link Tunable} class), puts it on NT
 * under /Tunables and writes the value back into the field when someone changes it.
 *
 * <p>Use {@link #registerTunableWatcher} to get a callback when something in a class changes, e.g.
 * to re-apply a motor config.
 */
public class TunableWatcher {

  private static final String QUALIFIED_NAME = "UseQualifiedName";
  private static final String NO_UNIT = "none";

  private static final List<TunableField> tunables = new ArrayList<>();
  private static final Map<Class<?>, List<Runnable>> tunableWatchers = new HashMap<>();
  private static boolean started = false;

  private TunableWatcher() {}

  /**
   * Scans the packages for tunables and starts checking them every loop. Call once from the robot
   * constructor.
   */
  public static void start(String... packages) {
    if (started) {
      return;
    }
    started = true;

    try (ScanResult scanResult =
        new ClassGraph()
            .enableClasspath()
            .acceptPackages(packages)
            .enableClassInfo()
            .enableFieldInfo()
            .enableAnnotationInfo()
            .ignoreFieldVisibility()
            .scan()) {
      Set<ClassInfo> classInfos = new LinkedHashSet<>();
      classInfos.addAll(scanResult.getClassesWithFieldAnnotation(Tunable.class.getName()));
      classInfos.addAll(scanResult.getClassesWithAnnotation(Tunable.class.getName()));

      for (var classInfo : classInfos) {
        boolean wholeClass = classInfo.hasAnnotation(Tunable.class.getName());
        for (var fieldInfo : classInfo.getDeclaredFieldInfo()) {
          boolean annotated = fieldInfo.hasAnnotation(Tunable.class.getName());
          if (wholeClass || annotated) {
            addField(classInfo, fieldInfo, annotated);
          }
        }
      }
    }

    Scheduler.getDefault().addPeriodic(TunableWatcher::update);
  }

  private static void addField(ClassInfo classInfo, FieldInfo fieldInfo, boolean annotated) {
    if (!fieldInfo.isStatic()) {
      return;
    }

    try {
      Class<?> owner = Class.forName(classInfo.getName());
      Field field = owner.getDeclaredField(fieldInfo.getName());

      if (Modifier.isFinal(field.getModifiers())) {
        // cant set these, and java inlines final primitives anyway. only complain if someone put
        // @Tunable right on it, finals inside a @Tunable class are just normal constants
        if (annotated) {
          DriverStationErrors.reportWarning(
              "Tunable " + classInfo.getName() + "." + field.getName() + " is final, skipping",
              false);
        }
        return;
      }

      field.setAccessible(true);
      Object defaultValue = field.get(null);

      String displayName = classInfo.getName() + "/" + fieldInfo.getName();
      Unit unit = defaultValue instanceof Measure<?> measure ? measure.unit() : null;

      var annotationInfo = fieldInfo.getAllAnnotationInfo(Tunable.class.getName());
      if (annotationInfo != null) {
        for (var parameter : annotationInfo.getParameterValues()) {
          if (parameter.getName().equals("name") && !parameter.getValue().equals(QUALIFIED_NAME)) {
            displayName = (String) parameter.getValue();
          } else if (parameter.getName().equals("unit") && !parameter.getValue().equals(NO_UNIT)) {
            unit = (Unit) Units.class.getField((String) parameter.getValue()).get(null);
          }
        }
      }

      if (defaultValue instanceof Measure<?>
          || defaultValue instanceof Double
          || defaultValue instanceof Integer
          || defaultValue instanceof Boolean) {
        addTunable(
            owner,
            field.getName(),
            displayName,
            field.getType(),
            Optional.ofNullable(unit),
            defaultValue);
      }
    } catch (ReflectiveOperationException e) {
      throw new RuntimeException(e);
    }
  }

  /** Adds a callback for when any tunable in that class changes. Runs on the main thread. */
  public static void registerTunableWatcher(Class<?> clazz, Runnable consumer) {
    tunableWatchers.computeIfAbsent(clazz, c -> new ArrayList<>()).add(consumer);
  }

  public static void addTunable(
      Class<?> parent,
      String fieldName,
      String displayName,
      Class<?> type,
      Optional<Unit> unit,
      Object defaultValue) {
    if (unit.isEmpty() && defaultValue instanceof Measure) {
      throw new RuntimeException("Units must be provided when using a Measure tunable");
    }

    try {
      Field field = parent.getDeclaredField(fieldName);
      field.setAccessible(true);
      MethodHandle setter = MethodHandles.lookup().unreflectSetter(field);

      String key = "/Tunables/" + displayName;
      LoggedNetworkInput source;
      if (defaultValue instanceof Measure value) {
        source = new LoggedNetworkNumber(key, value.in(unit.get()));
      } else if (defaultValue instanceof Integer value) {
        source = new LoggedNetworkNumber(key, value);
      } else if (defaultValue instanceof Boolean value) {
        source = new LoggedNetworkBoolean(key, value);
      } else {
        source = new LoggedNetworkNumber(key, (Double) defaultValue);
      }

      tunables.add(new TunableField(parent, fieldName, source, type, unit, setter, defaultValue));
    } catch (NoSuchFieldException | IllegalAccessException e) {
      throw new RuntimeException(e);
    }
  }

  /** Checks every tunable and writes anything that changed back into its field. */
  private static void update() {
    Set<Class<?>> changedClasses = new LinkedHashSet<>();

    for (var tunable : tunables) {
      Object newValue = tunable.read();
      if (Objects.equals(newValue, tunable.value)) {
        continue;
      }

      try {
        tunable.setter.invoke(newValue);
      } catch (Throwable e) {
        throw new RuntimeException(e);
      }
      tunable.value = newValue;
      changedClasses.add(tunable.parent);
    }

    for (var clazz : changedClasses) {
      for (var watcher : tunableWatchers.getOrDefault(clazz, List.of())) {
        watcher.run();
      }
    }
  }

  private static class TunableField {

    final Class<?> parent;
    final String name;
    final LoggedNetworkInput source;
    final Class<?> type;
    final Optional<Unit> unit;
    final MethodHandle setter;
    Object value;

    TunableField(
        Class<?> parent,
        String name,
        LoggedNetworkInput source,
        Class<?> type,
        Optional<Unit> unit,
        MethodHandle setter,
        Object value) {
      this.parent = parent;
      this.name = name;
      this.source = source;
      this.type = type;
      this.unit = unit;
      this.setter = setter;
      this.value = value;
    }

    /** Current value from NT, boxed as whatever type the field is. */
    Object read() {
      if (source instanceof LoggedNetworkBoolean bool) {
        return bool.get();
      }

      double number = ((LoggedNetworkNumber) source).get();
      if (Measure.class.isAssignableFrom(type)) {
        return unit.get().of(number);
      } else if (type == int.class || type == Integer.class) {
        return (int) number;
      } else {
        return number;
      }
    }
  }
}
