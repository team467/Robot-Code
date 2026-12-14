package tools;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

final class StudioField {
  private static final Path FILE =
      SourceEdit.ROBOT_SOURCES.resolve("constants/FieldConstants.java");
  private static final Path SETTINGS = Path.of("src/main/deploy/pathplanner/settings.json");
  private static final String NUM = "(-?\\d+(?:\\.\\d+)?)";
  private static final Pattern POSE =
      Pattern.compile(
          "public static final Pose2d (\\w+) =\\s*new Pose2d\\(\\s*"
              + NUM
              + ",\\s*"
              + NUM
              + ",\\s*([\\w.]+(?:\\([^()]*\\))?)\\s*\\);");
  private static final Pattern POINT =
      Pattern.compile(
          "public static final Translation2d (\\w+) =\\s*new Translation2d\\(\\s*"
              + NUM
              + ",\\s*"
              + NUM
              + "\\s*\\);");
  private static final Pattern NESTED = Pattern.compile("^(\\s+)public static final class (\\w+)");
  private static final Pattern DEGREES =
      Pattern.compile("Rotation2d\\.fromDegrees\\(" + NUM + "\\)");

  private StudioField() {}

  static Map<String, Object> state() {
    Map<String, Object> state = new LinkedHashMap<>();
    List<Object> poses = new ArrayList<>();
    state.put("poses", poses);
    state.put("robotSize", robotSize());
    state.put("file", "constants/FieldConstants.java");
    if (!Files.exists(FILE)) {
      state.put("missing", true);
      return state;
    }
    String text = Studio.read(FILE);
    Matcher pose = POSE.matcher(text);
    while (pose.find()) {
      Map<String, Object> entry = entry(text, pose);
      entry.put("heading", degrees(pose.group(4)));
      entry.put("fixed", pose.group(1).matches(".*(FACE|CENTER|TAG|WALL|CORNER).*"));
      poses.add(entry);
    }
    Matcher point = POINT.matcher(text);
    while (point.find()) {
      Map<String, Object> entry = entry(text, point);
      entry.put("fixed", true);
      poses.add(entry);
    }
    return state;
  }

  private static Map<String, Object> entry(String text, Matcher match) {
    Map<String, Object> entry = new LinkedHashMap<>();
    entry.put("id", id(text, match));
    entry.put("name", match.group(1));
    entry.put("x", Double.parseDouble(match.group(2)));
    entry.put("y", Double.parseDouble(match.group(3)));
    return entry;
  }

  private static double robotSize() {
    try {
      Map<String, Object> settings = StudioJson.object(StudioJson.parse(Studio.read(SETTINGS)));
      return Double.parseDouble(StudioJson.string(settings.get("robotWidth")));
    } catch (RuntimeException e) {
      return 0.9;
    }
  }

  private static String id(String text, Matcher match) {
    int lineStart = text.lastIndexOf('\n', match.start()) + 1;
    int indent = match.start() - lineStart;
    String group = "";
    for (String line : text.substring(0, lineStart).split("\n", -1)) {
      Matcher nested = NESTED.matcher(line);
      if (nested.find() && nested.group(1).length() < indent) {
        group = nested.group(2);
      } else if (line.startsWith("  }") && indent <= 2) {
        group = "";
      }
    }
    if (indent <= 2) {
      group = "";
    }
    return group.isEmpty() ? match.group(1) : group + "." + match.group(1);
  }

  private static Double degrees(String rotation) {
    Matcher degrees = DEGREES.matcher(rotation);
    if (degrees.matches()) {
      return Double.parseDouble(degrees.group(1));
    }
    return switch (rotation) {
      case "Rotation2d.ZERO", "Rotation2d.kZero", "new Rotation2d()" -> 0.0;
      case "Rotation2d.PI", "Rotation2d.kPi", "Rotation2d.k180deg" -> 180.0;
      case "Rotation2d.CCW_PI_2", "Rotation2d.kCCW_Pi_2", "Rotation2d.kCCW_90deg" -> 90.0;
      case "Rotation2d.CW_PI_2", "Rotation2d.kCW_Pi_2", "Rotation2d.kCW_90deg" -> -90.0;
      default -> null;
    };
  }

  private static double number(Object value, String what, double min, double max) {
    String text = StudioJson.string(value).strip();
    if (!text.matches("-?\\d{1,4}(\\.\\d{1,12})?")) {
      throw new IllegalArgumentException(what + " must be a number, not \"" + text + "\"");
    }
    double number = Double.parseDouble(text);
    if (number < min || number > max) {
      throw new IllegalArgumentException(what + " must be between " + min + " and " + max);
    }
    return number;
  }

  private static String metres(double value) {
    return String.format(Locale.ROOT, "%.3f", value);
  }

  static Map<String, Object> save(Map<String, Object> request) {
    Map<String, Object> changes = StudioJson.object(request.get("changes"));
    boolean apply = Boolean.TRUE.equals(request.get("apply"));
    String text = Studio.read(FILE);
    List<Object> diff = new ArrayList<>();
    StringBuilder result = new StringBuilder();
    Matcher pose = POSE.matcher(text);
    int copied = 0;
    int handled = 0;
    while (pose.find()) {
      Object change = changes.get(id(text, pose));
      if (change != null && pose.group(1).matches(".*(FACE|CENTER|TAG|WALL|CORNER).*")) {
        throw new IllegalArgumentException(pose.group(1) + " is a field feature and stays put.");
      }
      if (change == null) {
        continue;
      }
      handled++;
      Map<String, Object> wanted = StudioJson.object(change);
      String x = metres(number(wanted.get("x"), "x", -9.0, 9.0));
      String y = metres(number(wanted.get("y"), "y", -5.0, 5.0));
      String rotation = pose.group(4);
      Double current = degrees(rotation);
      if (wanted.get("heading") != null) {
        double heading = number(wanted.get("heading"), "heading", -360.0, 360.0);
        if (current == null || Math.abs(current - heading) > 0.05) {
          rotation = "Rotation2d.fromDegrees(" + String.format(Locale.ROOT, "%.1f", heading) + ")";
        }
      }
      String after =
          "public static final Pose2d "
              + pose.group(1)
              + " = new Pose2d("
              + x
              + ", "
              + y
              + ", "
              + rotation
              + ");";
      String before = pose.group().replaceAll("\\s+", " ");
      if (after.equals(before)) {
        continue;
      }
      int line = (int) text.substring(0, pose.start()).chars().filter(c -> c == '\n').count() + 1;
      diff.add(Studio.diffLine(line, before, after));
      result.append(text, copied, pose.start()).append(after);
      copied = pose.end();
    }
    if (handled != changes.size()) {
      throw new IllegalArgumentException("A pose that was moved is no longer in the file. Reload.");
    }
    result.append(text.substring(copied));
    if (apply && !diff.isEmpty()) {
      SourceEdit.write(FILE, result.toString());
    }
    return Studio.result("constants/FieldConstants.java", diff, apply);
  }

  static Map<String, Object> add(Map<String, Object> request) {
    String name = StudioJson.string(request.get("name")).strip().toUpperCase().replace(' ', '_');
    if (!name.matches("[A-Z][A-Z0-9_]{0,40}")) {
      throw new IllegalArgumentException(
          "Give the pose a name made of letters, digits and underscores, such as CLIMB_START");
    }
    String text = Studio.read(FILE);
    if (Pattern.compile("\\b" + name + "\\b").matcher(text).find()) {
      throw new IllegalArgumentException("FieldConstants already has something called " + name);
    }
    String anchor = "  private FieldConstants() {}";
    int at = text.lastIndexOf(anchor);
    if (at < 0) {
      throw new IllegalArgumentException("Could not find where to add the pose in FieldConstants");
    }
    String x = metres(number(request.get("x"), "x", -9.0, 9.0));
    String y = metres(number(request.get("y"), "y", -5.0, 5.0));
    String line =
        "  public static final Pose2d "
            + name
            + " = new Pose2d("
            + x
            + ", "
            + y
            + ", Rotation2d.fromDegrees(0.0));\n\n";
    SourceEdit.write(FILE, text.substring(0, at) + line + text.substring(at));
    return Map.of("saved", true, "name", name);
  }
}
