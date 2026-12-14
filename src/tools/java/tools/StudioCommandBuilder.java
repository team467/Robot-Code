package tools;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

final class StudioCommandBuilder {
  private static final Path FILE = SourceEdit.ROBOT_SOURCES.resolve("commands/CommandFactory.java");
  private static final Pattern BUILT =
      Pattern.compile(
          "\\n  public Command (\\w+)\\(\\) \\{\\s*return (Command\\s*\\.[^;]*);\\s*\\}\\n",
          Pattern.DOTALL);
  private static final String SECONDS = "\\d{1,3}(\\.\\d{1,3})?";

  private StudioCommandBuilder() {}

  static Map<String, Object> state() {
    Map<String, Object> state = new LinkedHashMap<>();
    List<Object> built = new ArrayList<>();
    state.put("built", built);
    state.put("ready", Files.exists(FILE));
    if (!Files.exists(FILE)) {
      return state;
    }
    Matcher method = BUILT.matcher(Studio.read(FILE));
    while (method.find()) {
      Map<String, Object> entry = new LinkedHashMap<>();
      entry.put("name", method.group(1));
      entry.put(
          "code", method.group(2).replaceAll("\\s+", " ").replace("( ", "(").replace(" .", "."));
      built.add(entry);
    }
    return state;
  }

  private static String seconds(Object value, String what) {
    String text = StudioJson.string(value).strip();
    if (!text.matches(SECONDS) || Double.parseDouble(text) <= 0.0) {
      throw new IllegalArgumentException(what + " needs a time in seconds, such as 0.5");
    }
    return text.contains(".") ? text : text + ".0";
  }

  private static String timeout(Map<String, Object> node) {
    Object value = node.get("timeout");
    if (value == null || StudioJson.string(value).isBlank()) {
      return "";
    }
    return ".withTimeout(Seconds.of(" + seconds(value, "A time limit") + "))";
  }

  private static String expression(Map<String, Object> node, String name, int depth, int[] count) {
    if (depth > 6 || ++count[0] > 60) {
      throw new IllegalArgumentException("That command is too large to build here.");
    }
    String kind = StudioJson.string(node.get("kind"));
    switch (kind) {
      case "wait" -> {
        String time = seconds(node.get("seconds"), "A wait");
        return "Command.waitFor(Seconds.of(" + time + ")).named(\"Wait " + time + "s\")";
      }
      case "command" -> {
        String call = StudioBindings.commandExpression(node.get("command"), node.get("arguments"));
        return call.substring("commands.".length()) + timeout(node);
      }
      case "group" -> {
        String type = StudioJson.string(node.get("type"));
        String owner = type.equals("ready") ? readyOwner(node) : "";
        List<String> children = new ArrayList<>();
        for (Object child : StudioJson.list(node.get("children"))) {
          children.add(expression(StudioJson.object(child), null, depth + 1, count));
        }
        if (children.size() < 2) {
          throw new IllegalArgumentException("Every group needs at least two steps.");
        }
        String group =
            switch (type) {
              case "sequence", "parallel", "race" ->
                  "Command." + type + "(" + String.join(", ", children) + ")";
              case "deadline" ->
                  "Command.parallel("
                      + children.get(0)
                      + ").optional("
                      + String.join(", ", children.subList(1, children.size()))
                      + ")";
              case "ready" ->
                  owner
                      + ".whenReady("
                      + children.get(0)
                      + ", "
                      + (children.size() == 2
                          ? children.get(1)
                          : "Command.sequence("
                              + String.join(", ", children.subList(1, children.size()))
                              + ").withAutomaticName()")
                      + ")";
              default -> throw new IllegalArgumentException("Pick how the steps run.");
            };
        if (type.equals("ready")) {
          return group + timeout(node);
        }
        return group
            + (name == null ? ".withAutomaticName()" : ".named(\"" + name + "\")")
            + timeout(node);
      }
      default -> throw new IllegalArgumentException("Unknown step " + kind);
    }
  }

  private static String readyOwner(Map<String, Object> node) {
    List<Object> children = StudioJson.list(node.get("children"));
    String first =
        children.isEmpty()
            ? ""
            : StudioJson.string(StudioJson.object(children.get(0)).get("command"));
    if (!first.contains(".")) {
      throw new IllegalArgumentException(
          "The top step of a When ready group has to be a subsystem's command.");
    }
    String owner = first.substring(0, first.indexOf('.'));
    for (Object entry : StudioBindings.commands()) {
      if (StudioJson.object(entry).get("id").equals(owner + ".whenReady")) {
        return owner;
      }
    }
    throw new IllegalArgumentException(owner + " has no whenReady command to wait with.");
  }

  private static String methodName(Map<String, Object> request) {
    String name = StudioJson.string(request.get("name")).replaceAll("\\s", "");
    if (!name.matches("[A-Za-z][A-Za-z0-9]{0,40}")) {
      throw new IllegalArgumentException("Give the command a name made of letters and digits.");
    }
    return Character.toLowerCase(name.charAt(0)) + name.substring(1);
  }

  private static String method(Map<String, Object> request) {
    String name = methodName(request);
    Map<String, Object> root = StudioJson.object(request.get("root"));
    if (!"group".equals(root.get("kind"))) {
      throw new IllegalArgumentException("Start with a group of steps.");
    }
    String display = Character.toUpperCase(name.charAt(0)) + name.substring(1);
    return "\n  public Command "
        + name
        + "() {\n    return "
        + expression(root, display, 0, new int[1])
        + ";\n  }\n";
  }

  static Map<String, Object> preview(Map<String, Object> request) {
    Map<String, Object> result = new LinkedHashMap<>();
    try {
      result.put("code", pretty(method(request)));
      result.put("ok", true);
    } catch (IllegalArgumentException e) {
      result.put("code", e.getMessage());
      result.put("ok", false);
    }
    return result;
  }

  private static String pretty(String method) {
    StringBuilder out = new StringBuilder();
    int depth = 2;
    boolean quoted = false;
    for (int i = 0; i < method.length(); i++) {
      char c = method.charAt(i);
      quoted ^= c == '"';
      boolean group =
          !quoted
              && c == '('
              && method.substring(0, i).matches("(?s).*(sequence|parallel|race|optional)");
      if (group) {
        depth++;
        out.append("(\n").append("  ".repeat(depth));
      } else if (!quoted && c == ',' && depth > 2) {
        out.append(",\n").append("  ".repeat(depth));
        i += method.charAt(i + 1) == ' ' ? 1 : 0;
      } else if (!quoted && c == ')' && method.startsWith(").", i) && closesGroup(method, i)) {
        depth--;
        out.append(')');
      } else {
        out.append(c);
      }
    }
    return out.toString().strip();
  }

  private static boolean closesGroup(String method, int at) {
    return method.startsWith(").withAutomaticName", at)
        || method.startsWith(").named(\"", at) && !method.startsWith(").named(\"Wait ", at)
        || method.startsWith(").optional(", at);
  }

  static Map<String, Object> create(Map<String, Object> request) {
    String name = methodName(request);
    String method = method(request);
    String text = Studio.read(FILE);
    if (Pattern.compile("\\b" + name + "\\b").matcher(text).find()) {
      throw new IllegalArgumentException("CommandFactory already has something called " + name);
    }
    int end = text.lastIndexOf('}');
    String updated = text.substring(0, end).stripTrailing() + "\n" + method + "}\n";
    updated = withImport(updated, "import org.wpilib.command3.Command;");
    if (method.contains("Seconds.of(")) {
      updated = withImport(updated, "import static org.wpilib.units.Units.Seconds;");
    }
    List<Object> imports = new ArrayList<>();
    collectImports(StudioJson.object(request.get("root")), imports);
    SourceEdit.write(FILE, StudioValues.withImports(updated, imports));
    return Map.of("saved", true, "name", name);
  }

  private static void collectImports(Map<String, Object> node, List<Object> imports) {
    if (node.get("imports") != null) {
      imports.addAll(StudioJson.list(node.get("imports")));
    }
    if (node.get("children") != null) {
      for (Object child : StudioJson.list(node.get("children"))) {
        collectImports(StudioJson.object(child), imports);
      }
    }
  }

  private static String withImport(String text, String line) {
    if (text.contains(line)) {
      return text;
    }
    int at = text.indexOf("import ");
    return text.substring(0, at) + line + "\n" + text.substring(at);
  }

  static Map<String, Object> remove(Map<String, Object> request) {
    String name = StudioJson.string(request.get("name"));
    String text = Studio.read(FILE);
    Matcher method = BUILT.matcher(text);
    while (method.find()) {
      if (method.group(1).equals(name)) {
        SourceEdit.write(
            FILE, text.substring(0, method.start()) + text.substring(method.end() - 1));
        return Map.of("saved", true);
      }
    }
    throw new IllegalArgumentException("That command is no longer in the file. Reload.");
  }
}
