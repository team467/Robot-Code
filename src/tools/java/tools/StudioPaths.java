package tools;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

final class StudioPaths {
  private static final Path DEPLOY = Path.of("src/main/deploy/pathplanner");
  private static final Path SOURCES = Path.of("src/main/java");
  private static final Path FILE =
      SourceEdit.ROBOT_SOURCES.resolve("commands/auto/PathEvents.java");
  private static final Pattern EVENT =
      Pattern.compile("new EventTrigger\\(\\s*\"([^\"]+)\"\\s*\\)");
  private static final Pattern NAMED =
      Pattern.compile("NamedCommands\\s*\\.registerCommand\\(\\s*\"([^\"]+)\"");
  private static final String ANCHOR = "public static void bind(CommandFactory commands) {";

  private StudioPaths() {}

  private record Use(String kind, String name) {}

  static Map<String, Object> state() {
    Map<String, List<String>> events = new TreeMap<>();
    Map<String, List<String>> named = new TreeMap<>();
    List<String> files = new ArrayList<>();
    List<String> unreadable = new ArrayList<>();
    for (Path file : deployFiles()) {
      String label = file.getFileName().toString();
      files.add(label);
      try {
        List<Use> uses = new ArrayList<>();
        collect(StudioJson.parse(Studio.read(file)), uses);
        for (Use use : uses) {
          List<String> where =
              (use.kind().equals("event") ? events : named)
                  .computeIfAbsent(use.name(), key -> new ArrayList<>());
          if (!where.contains(label)) {
            where.add(label);
          }
        }
      } catch (RuntimeException e) {
        unreadable.add(label);
      }
    }

    String code = allCode();
    List<String> boundEvents = matches(EVENT, code);
    List<String> boundNamed = matches(NAMED, code);
    List<Object> items = new ArrayList<>();
    events.forEach((name, where) -> items.add(item("event", name, where, boundEvents)));
    named.forEach((name, where) -> items.add(item("named", name, where, boundNamed)));
    for (String name : boundEvents) {
      if (!events.containsKey(name)) {
        items.add(unused("event", name));
      }
    }
    for (String name : boundNamed) {
      if (!named.containsKey(name)) {
        items.add(unused("named", name));
      }
    }

    Map<String, Object> state = new LinkedHashMap<>();
    state.put("items", items);
    state.put("files", files);
    state.put("unreadable", unreadable);
    state.put("canBind", Files.exists(FILE) && Studio.read(FILE).contains(ANCHOR));
    return state;
  }

  private static Map<String, Object> item(
      String kind, String name, List<String> where, List<String> bound) {
    Map<String, Object> item = new LinkedHashMap<>();
    item.put("kind", kind);
    item.put("name", name);
    item.put("files", where);
    item.put("bound", bound.contains(name));
    item.put("used", true);
    return item;
  }

  private static Map<String, Object> unused(String kind, String name) {
    Map<String, Object> item = item(kind, name, List.of(), List.of(name));
    item.put("used", false);
    return item;
  }

  private static void collect(Object node, List<Use> uses) {
    if (node instanceof List<?> list) {
      list.forEach(child -> collect(child, uses));
      return;
    }
    if (!(node instanceof Map<?, ?> map)) {
      return;
    }
    if (map.get("eventMarkers") instanceof List<?> markers) {
      for (Object marker : markers) {
        if (marker instanceof Map<?, ?> fields
            && fields.get("name") instanceof String name
            && !name.isBlank()) {
          uses.add(new Use("event", name));
        }
      }
    }
    if ("named".equals(map.get("type"))
        && map.get("data") instanceof Map<?, ?> data
        && data.get("name") instanceof String name
        && !name.isBlank()) {
      uses.add(new Use("named", name));
    }
    map.values().forEach(child -> collect(child, uses));
  }

  private static List<Path> deployFiles() {
    if (!Files.isDirectory(DEPLOY)) {
      return List.of();
    }
    try (Stream<Path> files = Files.walk(DEPLOY)) {
      return files
          .filter(
              file -> {
                String name = file.getFileName().toString();
                return name.endsWith(".path") || name.endsWith(".auto");
              })
          .sorted()
          .toList();
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private static String allCode() {
    StringBuilder code = new StringBuilder();
    try (Stream<Path> files = Files.walk(SOURCES)) {
      files
          .filter(file -> file.getFileName().toString().endsWith(".java"))
          .forEach(file -> code.append(Studio.read(file)).append('\n'));
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
    return code.toString();
  }

  private static List<String> matches(Pattern pattern, String text) {
    List<String> found = new ArrayList<>();
    Matcher matcher = pattern.matcher(text);
    while (matcher.find()) {
      if (!found.contains(matcher.group(1))) {
        found.add(matcher.group(1));
      }
    }
    return found;
  }

  static Map<String, Object> bind(Map<String, Object> request) {
    String kind = StudioJson.string(request.get("kind"));
    String name = StudioJson.string(request.get("name"));
    String trigger =
        request.get("trigger") == null ? "onTrue" : StudioJson.string(request.get("trigger"));
    if (!name.matches("[^\"\\\\\\r\\n]{1,80}") || !kind.matches("event|named")) {
      throw new IllegalArgumentException("That name cannot be bound from here.");
    }
    if (!trigger.matches("onTrue|whileTrue")) {
      throw new IllegalArgumentException("An event can start a command or run it while active.");
    }
    String command =
        StudioBindings.commandExpression(request.get("command"), request.get("arguments"));
    if (!Files.exists(FILE)) {
      throw new IllegalArgumentException("commands/auto/PathEvents.java is missing.");
    }
    String text = Studio.read(FILE);
    int at = text.indexOf(ANCHOR);
    if (at < 0) {
      throw new IllegalArgumentException("PathEvents.java has no bind(CommandFactory commands).");
    }
    if (matches(kind.equals("event") ? EVENT : NAMED, allCode()).contains(name)) {
      throw new IllegalArgumentException(name + " already has a command.");
    }
    String type = kind.equals("event") ? "EventTrigger" : "NamedCommands";
    String statement =
        kind.equals("event")
            ? "new EventTrigger(\"" + name + "\")." + trigger + "(" + command + ");"
            : "NamedCommands.registerCommand(\"" + name + "\", " + command + ");";
    int open = at + ANCHOR.length();
    int close = text.indexOf('}', open);
    String body = text.substring(open, close);
    String updated =
        text.substring(0, open)
            + (body.isBlank() ? "" : body.stripTrailing())
            + "\n    "
            + statement
            + "\n  "
            + text.substring(close);
    String importLine = "import com.pathplanner.lib.command3." + type + ";";
    if (!updated.contains(importLine)) {
      int firstImport = updated.indexOf("import ");
      updated =
          updated.substring(0, firstImport) + importLine + "\n" + updated.substring(firstImport);
    }
    SourceEdit.write(FILE, StudioValues.withImports(updated, request.get("imports")));
    return Map.of("saved", true, "statement", statement);
  }
}
