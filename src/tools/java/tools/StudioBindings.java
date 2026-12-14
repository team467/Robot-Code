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

final class StudioBindings {
  private static final Path FILE =
      SourceEdit.ROBOT_SOURCES.resolve("opmodes/teleop/TeleopBindings.java");
  private static final Path FACTORY =
      SourceEdit.ROBOT_SOURCES.resolve("commands/CommandFactory.java");
  private static final Path ROBOT = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");

  static final List<String> BUTTONS =
      List.of(
          "faceDown",
          "faceRight",
          "faceLeft",
          "faceUp",
          "leftBumper",
          "rightBumper",
          "leftTrigger",
          "rightTrigger",
          "dpadUp",
          "dpadDown",
          "dpadLeft",
          "dpadRight",
          "leftStick",
          "rightStick",
          "back",
          "start",
          "guide",
          "leftPaddle1",
          "rightPaddle1",
          "leftPaddle2",
          "rightPaddle2",
          "touchpad",
          "misc1");
  static final List<String> TRIGGERS =
      List.of("onTrue", "whileTrue", "toggleOnTrue", "onFalse", "whileFalse", "toggleOnFalse");

  private static final Pattern SECTION =
      Pattern.compile("static void (bind\\w+)\\(Robot robot\\) \\{");
  private static final Pattern BINDING =
      Pattern.compile(
          "(\\w+)\\s*\\.(\\w+)\\(\\)\\s*\\.("
              + String.join("|", TRIGGERS)
              + ")\\(\\s*([^;]+?)\\s*\\);");
  private static final Pattern FACTORY_FIELD = Pattern.compile("public final ([\\w.]+) (\\w+);");
  private static final Pattern COMMAND = Pattern.compile("public Command (\\w+)\\(([^)]*)\\)");
  private static final Pattern CONTROLLER =
      Pattern.compile("public final CommandGamepad (\\w+)\\b");

  private StudioBindings() {}

  private record Section(String name, int open, int close) {}

  static Map<String, Object> state() {
    Map<String, Object> state = new LinkedHashMap<>();
    state.put("buttons", BUTTONS);
    state.put("triggers", TRIGGERS);
    state.put("commands", commands());
    state.put("values", StudioValues.all());
    state.put("controllers", new ArrayList<>(controllers().keySet()));
    List<Object> sections = new ArrayList<>();
    List<Object> bindings = new ArrayList<>();
    state.put("sections", sections);
    state.put("bindings", bindings);
    if (!Files.exists(FILE)) {
      return state;
    }
    String text = Studio.read(FILE);
    for (Section section : sections(text)) {
      sections.add(section.name());
      Matcher binding = BINDING.matcher(text.substring(section.open(), section.close()));
      while (binding.find()) {
        if (!BUTTONS.contains(binding.group(2))) {
          continue;
        }
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("section", section.name());
        entry.put("controller", binding.group(1));
        entry.put("button", binding.group(2));
        entry.put("trigger", binding.group(3));
        entry.put("command", binding.group(4).replaceAll("\\s+", " "));
        entry.put("text", binding.group());
        bindings.add(entry);
      }
    }
    return state;
  }

  private static List<Section> sections(String text) {
    List<Section> sections = new ArrayList<>();
    Matcher section = SECTION.matcher(text);
    while (section.find()) {
      int depth = 1;
      int at = section.end();
      while (at < text.length() && depth > 0) {
        char c = text.charAt(at++);
        depth += c == '{' ? 1 : c == '}' ? -1 : 0;
      }
      sections.add(new Section(section.group(1), section.end(), at - 1));
    }
    return sections;
  }

  private static Map<String, String> controllers() {
    Map<String, String> controllers = new LinkedHashMap<>();
    if (Files.exists(ROBOT)) {
      Matcher field = CONTROLLER.matcher(Studio.read(ROBOT));
      while (field.find()) {
        String name = field.group(1);
        controllers.put(name.endsWith("Controller") ? name.replace("Controller", "") : name, name);
      }
    }
    return controllers;
  }

  static List<Object> commands() {
    List<Object> commands = new ArrayList<>();
    if (!Files.exists(FACTORY)) {
      return commands;
    }
    String factory = Studio.read(FACTORY);
    Matcher own = Pattern.compile("public Command (\\w+)\\(\\)").matcher(factory);
    while (own.find()) {
      Map<String, Object> entry = new LinkedHashMap<>();
      entry.put("id", own.group(1));
      entry.put("parameters", "");
      commands.add(entry);
    }
    Matcher field = FACTORY_FIELD.matcher(factory);
    while (field.find()) {
      String type = field.group(1);
      String owner = type.contains(".") ? type.substring(0, type.indexOf('.')) : type;
      Path source = find(owner + ".java");
      if (source == null) {
        continue;
      }
      String text = Studio.read(source);
      if (type.endsWith(".Commands")) {
        int nested = text.indexOf("class Commands");
        text = nested < 0 ? "" : text.substring(nested);
      }
      Matcher command = COMMAND.matcher(text);
      while (command.find()) {
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("id", field.group(2) + "." + command.group(1));
        entry.put("parameters", command.group(2).replaceAll("\\s+", " ").strip());
        entry.put("params", params(command.group(2)));
        if (!commands.contains(entry)) {
          commands.add(entry);
        }
      }
    }
    return commands;
  }

  private static List<Object> params(String declaration) {
    List<Object> params = new ArrayList<>();
    int depth = 0;
    StringBuilder current = new StringBuilder();
    for (char c : (declaration + ",").toCharArray()) {
      depth += c == '<' ? 1 : c == '>' ? -1 : 0;
      if (c != ',' || depth > 0) {
        current.append(c);
        continue;
      }
      String param = current.toString().replaceAll("\\s+", " ").strip();
      current.setLength(0);
      int space = param.lastIndexOf(' ');
      if (space > 0) {
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("type", param.substring(0, space).replace("final ", "").strip());
        entry.put("name", param.substring(space + 1));
        params.add(entry);
      }
    }
    return params;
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

  static String commandExpression(Object command, Object arguments) {
    String id = StudioJson.string(command);
    String args = arguments == null ? "" : StudioJson.string(arguments).strip();
    Map<String, Object> known = null;
    for (Object entry : commands()) {
      Map<String, Object> candidate = StudioJson.object(entry);
      boolean takesArguments = !StudioJson.string(candidate.get("parameters")).isEmpty();
      if (candidate.get("id").equals(id) && (known == null || takesArguments == !args.isEmpty())) {
        known = candidate;
      }
    }
    if (known == null) {
      throw new IllegalArgumentException("There is no command called " + id);
    }
    String parameters = StudioJson.string(known.get("parameters"));
    if (parameters.isEmpty() && !args.isEmpty()) {
      throw new IllegalArgumentException(id + " takes no arguments");
    }
    if (!parameters.isEmpty() && args.isEmpty()) {
      throw new IllegalArgumentException(id + " needs arguments: " + parameters);
    }
    int depth = 0;
    for (char c : args.toCharArray()) {
      depth += c == '(' ? 1 : c == ')' ? -1 : 0;
      if (depth < 0 || c == ';' || c == '{' || c == '}' || c == '\n' || c == '\r') {
        throw new IllegalArgumentException("Those arguments are not a simple value list");
      }
    }
    if (depth != 0 || args.length() > 200) {
      throw new IllegalArgumentException("Those arguments are not a simple value list");
    }
    return "commands." + id + "(" + args + ")";
  }

  static Map<String, Object> add(Map<String, Object> request) {
    String sectionName = StudioJson.string(request.get("section"));
    String controller = StudioJson.string(request.get("controller"));
    String button = StudioJson.string(request.get("button"));
    String trigger = StudioJson.string(request.get("trigger"));
    Map<String, String> controllers = controllers();
    if (!controllers.containsKey(controller)
        || !BUTTONS.contains(button)
        || !TRIGGERS.contains(trigger)) {
      throw new IllegalArgumentException("Pick a controller, a button and when it should run.");
    }
    String statement =
        controller
            + "."
            + button
            + "()."
            + trigger
            + "("
            + commandExpression(request.get("command"), request.get("arguments"))
            + ");";

    String text = Studio.read(FILE);
    Section section =
        sections(text).stream()
            .filter(candidate -> candidate.name().equals(sectionName))
            .findFirst()
            .orElseThrow(() -> new IllegalArgumentException("No section called " + sectionName));
    String body = text.substring(section.open(), section.close());
    if (body.replaceAll("\\s+", "").contains(statement.replaceAll("\\s+", ""))) {
      throw new IllegalArgumentException("That binding is already there.");
    }
    StringBuilder declarations = new StringBuilder();
    if (!Pattern.compile("\\b" + controller + " =").matcher(body).find()) {
      declarations
          .append("\n    CommandGamepad ")
          .append(controller)
          .append(" = robot.")
          .append(controllers.get(controller))
          .append(";");
    }
    if (!Pattern.compile("\\bcommands =").matcher(body).find()) {
      declarations.append("\n    CommandFactory commands = robot.commands;");
    }
    String updated =
        declarations
            + (body.isBlank() ? "" : body.stripTrailing())
            + (declarations.isEmpty() || !body.isBlank() ? "\n" : "\n\n")
            + "    "
            + statement
            + "\n  ";
    SourceEdit.write(
        FILE,
        StudioValues.withImports(
            text.substring(0, section.open()) + updated + text.substring(section.close()),
            request.get("imports")));
    return Map.of("saved", true, "statement", statement);
  }

  static Map<String, Object> remove(Map<String, Object> request) {
    String sectionName = StudioJson.string(request.get("section"));
    String statement = StudioJson.string(request.get("text"));
    String text = Studio.read(FILE);
    for (Section section : sections(text)) {
      if (!section.name().equals(sectionName)) {
        continue;
      }
      int at = text.indexOf(statement, section.open());
      if (at < 0 || at > section.close() || !BINDING.matcher(statement).matches()) {
        break;
      }
      int start = text.lastIndexOf('\n', at);
      int end = at + statement.length();
      if (!text.substring(start + 1, at).isBlank()) {
        start = at - 1;
      }
      SourceEdit.write(FILE, text.substring(0, start) + text.substring(end));
      return Map.of("saved", true);
    }
    throw new IllegalArgumentException("That binding is no longer in the file. Reload.");
  }
}
