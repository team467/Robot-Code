package tools;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

final class StudioLeds {
  private static final Path FILE =
      SourceEdit.ROBOT_SOURCES.resolve("mechanisms/leds/LedRules.java");
  private static final Path CONSTANTS =
      SourceEdit.ROBOT_SOURCES.resolve("mechanisms/leds/LedsConstants.java");
  private static final Path ROBOT = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");
  private static final String ANCHOR = "public static void add(Leds leds, Robot robot) {";
  private static final Pattern RULE =
      Pattern.compile(
          "leds\\s*\\.when\\(\\s*\"([^\"]*)\",\\s*([\\w.]+::\\w+),\\s*Leds\\.(\\w+)\\(([^()]*)\\)\\s*\\);");
  private static final Pattern FIELD = Pattern.compile("public final (\\w+) (\\w+)\\b");
  private static final Pattern STATE = Pattern.compile("public boolean (\\w+)\\(\\)");
  private static final Pattern LENGTH = Pattern.compile("int LENGTH = (\\d+);");
  private static final Map<String, String> PATTERNS =
      Map.of(
          "solid", "c",
          "blink", "cs",
          "breathe", "cs",
          "rainbow", "s",
          "chase", "cs",
          "gradient", "ccs");
  private static final Map<String, String> BUILT_IN = new LinkedHashMap<>();

  static {
    BUILT_IN.put("Leds::disabled", "Robot is disabled");
    BUILT_IN.put("Leds::autonomous", "Autonomous is running");
    BUILT_IN.put("Leds::teleop", "Teleop is running");
    BUILT_IN.put("Leds::redAlliance", "On the red alliance");
    BUILT_IN.put("Leds::always", "Always (use as the last rule)");
  }

  private StudioLeds() {}

  private record Body(int open, int close) {}

  static Map<String, Object> state() {
    Map<String, Object> state = new LinkedHashMap<>();
    List<Object> rules = new ArrayList<>();
    state.put("rules", rules);
    state.put("conditions", conditions());
    state.put("length", length());
    state.put("ready", Files.exists(FILE) && Studio.read(FILE).contains(ANCHOR));
    if (!Files.exists(FILE)) {
      return state;
    }
    String text = Studio.read(FILE);
    Matcher rule = RULE.matcher(text);
    while (rule.find()) {
      Map<String, Object> entry = new LinkedHashMap<>();
      entry.put("name", rule.group(1));
      entry.put("condition", rule.group(2));
      entry.put("pattern", rule.group(3));
      List<Object> arguments = new ArrayList<>();
      for (String argument : rule.group(4).split(",")) {
        if (!argument.isBlank()) {
          arguments.add(argument.strip().replace("\"", ""));
        }
      }
      entry.put("arguments", arguments);
      rules.add(entry);
    }
    return state;
  }

  private static int length() {
    if (Files.exists(CONSTANTS)) {
      Matcher length = LENGTH.matcher(Studio.read(CONSTANTS));
      if (length.find()) {
        return Integer.parseInt(length.group(1));
      }
    }
    return 60;
  }

  private static List<Object> conditions() {
    List<Object> conditions = new ArrayList<>();
    BUILT_IN.forEach((id, label) -> conditions.add(condition(id, label)));
    if (!Files.exists(ROBOT)) {
      return conditions;
    }
    Matcher field = FIELD.matcher(Studio.read(ROBOT));
    while (field.find()) {
      Path source = find(field.group(1) + ".java");
      if (source == null || !source.toString().replace('\\', '/').contains("/mechanisms/")) {
        continue;
      }
      String text = Studio.read(source);
      int nested = text.indexOf("class Commands");
      String own = nested < 0 ? text : text.substring(0, nested);
      List<String> states = new ArrayList<>();
      Matcher method = STATE.matcher(own);
      while (method.find()) {
        states.add(method.group(1));
      }
      if (own.contains("extends StateMechanism") && !states.contains("atRequestedState")) {
        states.add("atRequestedState");
      }
      for (String name : states) {
        conditions.add(
            condition(
                "robot." + field.group(2) + "::" + name, field.group(1) + ": " + words(name)));
      }
    }
    return conditions;
  }

  private static String words(String method) {
    if (method.equals("atRequestedState")) {
      return "reached its requested state";
    }
    return method.replaceAll("([a-z])([A-Z])", "$1 $2").toLowerCase();
  }

  private static Map<String, Object> condition(String id, String label) {
    Map<String, Object> entry = new LinkedHashMap<>();
    entry.put("id", id);
    entry.put("label", label);
    return entry;
  }

  private static Path find(String fileName) {
    try (Stream<Path> files = Files.walk(SourceEdit.ROBOT_SOURCES)) {
      return files
          .filter(file -> file.getFileName().toString().equals(fileName))
          .findFirst()
          .orElse(null);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  static Map<String, Object> create() {
    Path folder = FILE.getParent();
    Path templates = Path.of("src/tools/resources/studio/leds");
    List<String> lines = new ArrayList<>();
    try {
      Files.createDirectories(folder);
      for (String name : List.of("Leds", "LedsConstants", "LedRules")) {
        Path target = folder.resolve(name + ".java");
        if (Files.exists(target)) {
          continue;
        }
        SourceEdit.write(target, Studio.read(templates.resolve(name + ".java.txt")));
        lines.add("Created mechanisms/leds/" + name + ".java");
      }
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }

    SourceEdit edit = SourceEdit.begin();
    Path schematic = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
    if (!edit.has(schematic, " LED_PORT ")) {
      edit.insertBefore(
          schematic,
          "\n  private static int forRobot(",
          "  public static final int LED_PORT = forRobot(5, 5, 5);\n");
    }
    if (!edit.has(ROBOT, "new Leds()")) {
      edit.addImport(ROBOT, "first.robot.mechanisms.leds.Leds");
      edit.insertBefore(
          ROBOT,
          "  @NotLogged public final CommandGamepad driverController",
          "  @NotLogged public final Leds leds = new Leds();\n");
    }
    if (!edit.has(ROBOT, "LedRules.add(")) {
      edit.addImport(ROBOT, "first.robot.mechanisms.leds.LedRules");
      edit.insertBefore(
          ROBOT, "\n    registerCommandOpModes();", "    LedRules.add(leds, this);\n");
    }
    if (!edit.has(ROBOT, "leds.periodic();")) {
      edit.insertAfter(ROBOT, "StateComponent.applyAllOutputs();\n", "    leds.periodic();\n");
    }
    if (edit.ok()) {
      edit.save();
      lines.add("Wired the LED strip into Schematic and Robot.");
      lines.add(
          "Set LED_PORT in Schematic.java and LENGTH in LedsConstants.java to match the robot.");
    } else {
      lines.add("The files are ready, but the wiring was NOT added, because:");
      edit.problems().forEach(problem -> lines.add("  " + problem));
      lines.add(
          "Add by hand: LED_PORT in Schematic, and in Robot a Leds field, LedRules.add(leds, this)"
              + " in the constructor and leds.periodic() in robotPeriodic.");
    }
    lines.add("Run ./gradlew spotlessApply build to format and check it.");
    return Map.of("saved", true, "output", String.join("\n", lines));
  }

  private static Body body(String text) {
    int at = text.indexOf(ANCHOR);
    if (at < 0) {
      throw new IllegalArgumentException("LedRules.java has no add(Leds leds, Robot robot).");
    }
    int open = at + ANCHOR.length();
    return new Body(open, text.indexOf('}', open));
  }

  private static List<String> statements(String body) {
    List<String> statements = new ArrayList<>();
    Matcher rule = RULE.matcher(body);
    while (rule.find()) {
      statements.add(rule.group().replaceAll("\\s+", " ").replace("( ", "(").replace(" )", ")"));
    }
    return statements;
  }

  private static Map<String, Object> rewrite(String text, Body body, List<String> statements) {
    StringBuilder updated = new StringBuilder(text.substring(0, body.open()));
    for (String statement : statements) {
      updated.append("\n    ").append(statement);
    }
    updated.append(statements.isEmpty() ? "" : "\n  ").append(text.substring(body.close()));
    SourceEdit.write(FILE, updated.toString());
    return Map.of("saved", true);
  }

  private static void requireOnlyRules(String body) {
    if (!RULE.matcher(body).replaceAll("").isBlank()) {
      throw new IllegalArgumentException(
          "LedRules.java has hand-written code in add(), so edit it in the Java file.");
    }
  }

  static Map<String, Object> add(Map<String, Object> request) {
    String name = StudioJson.string(request.get("name")).strip();
    String condition = StudioJson.string(request.get("condition"));
    String pattern = StudioJson.string(request.get("pattern"));
    if (!name.matches("[A-Za-z0-9 _.,:+-]{1,40}")) {
      throw new IllegalArgumentException("Give the rule a short name using letters and digits.");
    }
    boolean known =
        conditions().stream()
            .anyMatch(entry -> StudioJson.object(entry).get("id").equals(condition));
    if (!known || !PATTERNS.containsKey(pattern)) {
      throw new IllegalArgumentException("Pick a state and a pattern.");
    }
    List<Object> colors = StudioJson.list(request.get("colors"));
    List<String> arguments = new ArrayList<>();
    int color = 0;
    for (char kind : PATTERNS.get(pattern).toCharArray()) {
      if (kind == 'c') {
        String hex =
            color < colors.size() ? StudioJson.string(colors.get(color++)).toLowerCase() : "";
        if (!hex.matches("#[0-9a-f]{6}")) {
          throw new IllegalArgumentException("Colours must look like #aabbcc.");
        }
        arguments.add("\"" + hex + "\"");
      } else {
        String seconds = StudioJson.string(request.get("seconds")).strip();
        if (!seconds.matches("\\d{1,3}(\\.\\d{1,3})?") || Double.parseDouble(seconds) < 0.05) {
          throw new IllegalArgumentException("The time must be at least 0.05 seconds.");
        }
        arguments.add(seconds.contains(".") ? seconds : seconds + ".0");
      }
    }
    String text = Studio.read(FILE);
    Body body = body(text);
    String inside = text.substring(body.open(), body.close());
    requireOnlyRules(inside);
    List<String> statements = statements(inside);
    String statement =
        "leds.when(\""
            + name
            + "\", "
            + condition
            + ", Leds."
            + pattern
            + "("
            + String.join(", ", arguments)
            + "));";
    int index = Math.min(statements.size(), Math.max(0, position(request.get("index"), 0)));
    statements.add(index, statement);
    return rewrite(text, body, statements);
  }

  private static int position(Object value, int fallback) {
    String text = value == null ? "" : StudioJson.string(value).strip();
    if (text.endsWith(".0")) {
      text = text.substring(0, text.length() - 2);
    }
    return text.matches("\\d{1,3}") ? Integer.parseInt(text) : fallback;
  }

  static Map<String, Object> change(Map<String, Object> request) {
    String action = StudioJson.string(request.get("action"));
    String text = Studio.read(FILE);
    Body body = body(text);
    String inside = text.substring(body.open(), body.close());
    requireOnlyRules(inside);
    List<String> statements = statements(inside);
    int index = position(request.get("index"), -1);
    if (index < 0 || index >= statements.size()) {
      throw new IllegalArgumentException("That rule is no longer in the file. Reload.");
    }
    switch (action) {
      case "remove" -> statements.remove(index);
      case "up" -> {
        if (index > 0) {
          statements.add(index - 1, statements.remove(index));
        }
      }
      case "down" -> {
        if (index < statements.size() - 1) {
          statements.add(index + 1, statements.remove(index));
        }
      }
      default -> throw new IllegalArgumentException("Unknown change " + action);
    }
    return rewrite(text, body, statements);
  }
}
