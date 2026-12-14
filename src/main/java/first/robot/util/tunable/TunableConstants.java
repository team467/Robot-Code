package first.robot.util.tunable;

import first.robot.Constants;
import java.io.IOException;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.net.URISyntaxException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.jar.JarFile;
import java.util.stream.Stream;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;

public final class TunableConstants {
  private static final String ROOT = "/Tuning";
  private static final String CONSTANTS_SUFFIX = "Constants";

  private abstract static class Entry {
    final Field field;
    final String key;

    Entry(Field field, String key) {
      this.field = field;
      this.key = key;
    }

    abstract void poll();

    abstract boolean apply() throws IllegalAccessException;
  }

  private static final class DoubleEntry extends Entry {
    private final LoggedNetworkNumber input;
    private double applied;

    DoubleEntry(Field field, String key) throws IllegalAccessException {
      super(field, key);
      input = new LoggedNetworkNumber(key, field.getDouble(null));
      applied = field.getDouble(null);
    }

    @Override
    void poll() {
      input.periodic();
    }

    @Override
    boolean apply() throws IllegalAccessException {
      double value = input.get();
      if (value == applied) {
        return false;
      }
      field.setDouble(null, value);
      applied = value;
      return true;
    }
  }

  private static final class IntEntry extends Entry {
    private final LoggedNetworkNumber input;
    private int applied;

    IntEntry(Field field, String key) throws IllegalAccessException {
      super(field, key);
      input = new LoggedNetworkNumber(key, field.getInt(null));
      applied = field.getInt(null);
    }

    @Override
    void poll() {
      input.periodic();
    }

    @Override
    boolean apply() throws IllegalAccessException {
      int value = (int) Math.round(input.get());
      if (value == applied) {
        return false;
      }
      field.setInt(null, value);
      applied = value;
      return true;
    }
  }

  private static final class BooleanEntry extends Entry {
    private final LoggedNetworkBoolean input;
    private boolean applied;

    BooleanEntry(Field field, String key) throws IllegalAccessException {
      super(field, key);
      input = new LoggedNetworkBoolean(key, field.getBoolean(null));
      applied = field.getBoolean(null);
    }

    @Override
    void poll() {
      input.periodic();
    }

    @Override
    boolean apply() throws IllegalAccessException {
      boolean value = input.get();
      if (value == applied) {
        return false;
      }
      field.setBoolean(null, value);
      applied = value;
      return true;
    }
  }

  private static final class MeasureEntry extends Entry {
    private final LoggedNetworkNumber input;
    private final Unit unit;
    private double applied;

    MeasureEntry(Field field, String key) throws IllegalAccessException {
      super(field, key);
      Measure<?> coded = (Measure<?>) field.get(null);
      unit = coded.unit();
      applied = coded.magnitude();
      input = new LoggedNetworkNumber(key, applied);
    }

    @Override
    void poll() {
      input.periodic();
    }

    @Override
    boolean apply() throws IllegalAccessException {
      double value = input.get();
      if (value == applied) {
        return false;
      }
      field.set(null, unit.of(value));
      applied = value;
      return true;
    }
  }

  private static final List<Entry> entries = new ArrayList<>();
  private static final Set<Class<?>> registered = new HashSet<>();

  private TunableConstants() {}

  public static void register(Class<?>... constantsClasses) {
    register(Constants.TUNING_MODE, constantsClasses);
  }

  public static void registerAll(Class<?> anchor) {
    registerAll(Constants.TUNING_MODE, anchor);
  }

  static void registerAll(boolean tuningMode, Class<?> anchor) {
    if (!tuningMode) {
      return;
    }
    for (String className : classNamesNear(anchor)) {
      Class<?> candidate;
      try {
        candidate = Class.forName(className, false, anchor.getClassLoader());
      } catch (ClassNotFoundException | LinkageError e) {
        continue;
      }
      if (candidate.isAnnotationPresent(Tunable.class)) {
        register(true, candidate);
      }
    }
  }

  private static List<String> classNamesNear(Class<?> anchor) {
    try {
      Path location = Path.of(anchor.getProtectionDomain().getCodeSource().getLocation().toURI());
      return classNamesIn(location, anchor.getPackageName());
    } catch (URISyntaxException | RuntimeException e) {
      throw new IllegalStateException("Cannot look for @Tunable classes near " + anchor, e);
    }
  }

  static List<String> classNamesIn(Path location, String packageName) {
    String prefix = packageName.replace('.', '/') + "/";
    List<String> resources = new ArrayList<>();
    try {
      if (Files.isDirectory(location)) {
        try (Stream<Path> files = Files.walk(location)) {
          files.forEach(
              file -> resources.add(location.relativize(file).toString().replace('\\', '/')));
        }
      } else {
        try (JarFile jar = new JarFile(location.toFile())) {
          jar.stream().forEach(entry -> resources.add(entry.getName()));
        }
      }
    } catch (IOException e) {
      throw new IllegalStateException("Cannot look for @Tunable classes in " + location, e);
    }

    List<String> names = new ArrayList<>();
    for (String resource : resources) {
      if (resource.startsWith(prefix) && resource.endsWith(".class")) {
        names.add(resource.substring(0, resource.length() - ".class".length()).replace('/', '.'));
      }
    }
    Collections.sort(names);
    return names;
  }

  static void register(boolean tuningMode, Class<?>... constantsClasses) {
    if (!tuningMode) {
      return;
    }
    for (Class<?> constantsClass : constantsClasses) {
      if (!registered.add(constantsClass)) {
        continue;
      }
      boolean wholeClass = constantsClass.isAnnotationPresent(Tunable.class);
      for (Field field : constantsClass.getDeclaredFields()) {
        Tunable tunable = field.getAnnotation(Tunable.class);
        if (tunable != null) {
          entries.add(createEntry(constantsClass, field, tunable.key()));
        } else if (wholeClass && isTunableByDefault(field)) {
          entries.add(createEntry(constantsClass, field, ""));
        }
      }
    }
  }

  public static void update() {
    boolean changed = false;
    for (Entry entry : entries) {
      try {
        changed |= entry.apply();
      } catch (IllegalAccessException e) {
        throw new IllegalStateException("Cannot write tunable " + entry.key, e);
      }
    }
    TunableWatchdog.update(changed);
  }

  public static String keyFor(Class<?> constantsClass, String fieldName) {
    String group = constantsClass.getSimpleName();
    if (group.endsWith(CONSTANTS_SUFFIX) && group.length() > CONSTANTS_SUFFIX.length()) {
      group = group.substring(0, group.length() - CONSTANTS_SUFFIX.length());
    }
    return ROOT + "/" + group + "/" + fieldName + unitSuffix(constantsClass, fieldName);
  }

  private static String unitSuffix(Class<?> constantsClass, String fieldName) {
    try {
      Field field = constantsClass.getDeclaredField(fieldName);
      if (!Measure.class.isAssignableFrom(field.getType())
          || !Modifier.isStatic(field.getModifiers())) {
        return "";
      }
      field.setAccessible(true);
      Measure<?> coded = (Measure<?>) field.get(null);
      return coded == null ? "" : " (" + coded.unit().name() + ")";
    } catch (NoSuchFieldException | IllegalAccessException e) {
      return "";
    }
  }

  public static void pollForTesting() {
    entries.forEach(Entry::poll);
  }

  private static boolean isTunableByDefault(Field field) {
    int modifiers = field.getModifiers();
    Class<?> type = field.getType();
    return Modifier.isStatic(modifiers)
        && !Modifier.isFinal(modifiers)
        && !field.isSynthetic()
        && (type == double.class
            || type == int.class
            || type == boolean.class
            || Measure.class.isAssignableFrom(type));
  }

  private static Entry createEntry(Class<?> constantsClass, Field field, String keyOverride) {
    String key =
        keyOverride.isEmpty()
            ? keyFor(constantsClass, field.getName())
            : keyFor(constantsClass, keyOverride) + unitSuffix(constantsClass, field.getName());
    String description = constantsClass.getSimpleName() + "." + field.getName();

    int modifiers = field.getModifiers();
    if (!Modifier.isStatic(modifiers)) {
      throw new IllegalStateException("@Tunable " + description + " must be static");
    }
    if (Modifier.isFinal(modifiers)) {
      throw new IllegalStateException(
          "@Tunable " + description + " must not be final, or the dashboard cannot change it");
    }

    try {
      field.setAccessible(true);
      Class<?> type = field.getType();
      if (type == double.class) {
        return new DoubleEntry(field, key);
      }
      if (type == int.class) {
        return new IntEntry(field, key);
      }
      if (type == boolean.class) {
        return new BooleanEntry(field, key);
      }
      if (Measure.class.isAssignableFrom(type)) {
        if (field.get(null) == null) {
          throw new IllegalStateException(
              "@Tunable " + description + " needs a starting value, which also sets its unit");
        }
        return new MeasureEntry(field, key);
      }
    } catch (IllegalAccessException e) {
      throw new IllegalStateException("Cannot read @Tunable " + description, e);
    }
    throw new IllegalStateException(
        "@Tunable "
            + description
            + " must be a double, int, boolean or a unit measure, not "
            + field.getType());
  }
}
