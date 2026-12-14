package tools;

import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

final class StudioValues {
  private static final Path PATHS = Path.of("src/main/deploy/pathplanner/paths");
  private static final Pattern PACKAGE = Pattern.compile("^package ([\\w.]+);", Pattern.MULTILINE);
  private static final Pattern TYPE =
      Pattern.compile(
          "^(\\s*)(public |protected |private )?(?:static )?(?:final |abstract )?"
              + "(?:class|interface|record|enum) (\\w+)");
  private static final Pattern FIELD =
      Pattern.compile("^(\\s*)public static (?:final )?([\\w.<>\\[\\], ]+?) (\\w+) =");
  private static final Pattern METHOD =
      Pattern.compile("^(\\s*)public static ([\\w.<>\\[\\], ]+?) (\\w+)\\(\\)\\s*\\{");

  private static final Path ROBOT = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");
  private static final Pattern ROBOT_FIELD =
      Pattern.compile(
          "^  (?:@\\w+ )*public final ([\\w.<>\\[\\], ]+?) (\\w+) =", Pattern.MULTILINE);
  private static final Pattern ROBOT_METHOD =
      Pattern.compile("^  public ([\\w.<>\\[\\], ]+?) (\\w+)\\(\\)\\s*\\{", Pattern.MULTILINE);

  private StudioValues() {}

  private static void scanRobot(List<Object> values) {
    if (!Files.exists(ROBOT)) {
      return;
    }
    String text = Studio.read(ROBOT);
    Matcher field = ROBOT_FIELD.matcher(text);
    while (field.find()) {
      Map<String, Object> value =
          value(field.group(1).strip(), "robot." + field.group(2), "", "", "This robot");
      value.put("robot", true);
      values.add(value);
    }
    Matcher method = ROBOT_METHOD.matcher(text);
    while (method.find()) {
      String type = method.group(1).strip();
      if (type.equals("void") || type.equals("static void")) {
        continue;
      }
      Map<String, Object> value =
          value(
              type,
              "robot." + method.group(2) + "()",
              "robot::" + method.group(2),
              "",
              "This robot");
      value.put("robot", true);
      values.add(value);
    }
  }

  private record Scope(int indent, String name, boolean hidden) {}

  static List<Object> all() {
    List<Object> values = new ArrayList<>();
    try (Stream<Path> files = Files.walk(SourceEdit.ROBOT_SOURCES)) {
      files
          .filter(file -> file.getFileName().toString().endsWith(".java"))
          .sorted()
          .forEach(file -> scan(file, values));
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
    scanRobot(values);
    if (Files.isDirectory(PATHS)) {
      try (Stream<Path> files = Files.list(PATHS)) {
        files
            .map(file -> file.getFileName().toString())
            .filter(name -> name.endsWith(".path"))
            .sorted()
            .forEach(
                name -> {
                  String path = name.substring(0, name.length() - ".path".length());
                  if (path.matches("[^\"\\\\]+")) {
                    values.add(value("path", "\"" + path + "\"", "", "", "PathPlanner paths"));
                  }
                });
      } catch (IOException e) {
        throw new UncheckedIOException(e);
      }
    }
    return values;
  }

  private static Map<String, Object> value(
      String type, String code, String reference, String importName, String group) {
    Map<String, Object> value = new LinkedHashMap<>();
    value.put("type", type);
    value.put("code", code);
    value.put("reference", reference);
    value.put("import", importName);
    value.put("group", group);
    return value;
  }

  private static void scan(Path file, List<Object> values) {
    String text = Studio.read(file);
    Matcher packageName = PACKAGE.matcher(text);
    if (!packageName.find()) {
      return;
    }
    List<Scope> scopes = new ArrayList<>();
    for (String line : text.split("\n", -1)) {
      Matcher type = TYPE.matcher(line);
      if (type.find()) {
        int indent = type.group(1).length();
        scopes.removeIf(scope -> scope.indent() >= indent);
        scopes.add(new Scope(indent, type.group(3), "private ".equals(type.group(2))));
        continue;
      }
      Matcher field = FIELD.matcher(line);
      Matcher method = METHOD.matcher(line);
      boolean isField = field.find();
      if (!isField && !method.find()) {
        continue;
      }
      Matcher member = isField ? field : method;
      int indent = member.group(1).length();
      scopes.removeIf(scope -> scope.indent() >= indent);
      if (scopes.isEmpty() || scopes.stream().anyMatch(Scope::hidden)) {
        continue;
      }
      String owner = String.join(".", scopes.stream().map(Scope::name).toArray(String[]::new));
      String importName = packageName.group(1) + "." + scopes.get(0).name();
      String valueType = member.group(2).strip();
      if (valueType.equals("void") || valueType.equals("class")) {
        continue;
      }
      values.add(
          isField
              ? value(valueType, owner + "." + member.group(3), "", importName, owner)
              : value(
                  valueType,
                  owner + "." + member.group(3) + "()",
                  owner + "::" + member.group(3),
                  importName,
                  owner));
    }
  }

  static String withImports(String text, Object requested) {
    if (requested == null) {
      return text;
    }
    Set<String> known = new LinkedHashSet<>();
    for (Object value : all()) {
      known.add(StudioJson.string(StudioJson.object(value).get("import")));
    }
    Matcher packageName = PACKAGE.matcher(text);
    String own = packageName.find() ? packageName.group(1) : "";
    String updated = text;
    for (Object item : StudioJson.list(requested)) {
      String name = StudioJson.string(item);
      if (name.isEmpty()) {
        continue;
      }
      if (!known.contains(name)) {
        throw new IllegalArgumentException("Unknown class " + name);
      }
      String line = "import " + name + ";";
      boolean samePackage = name.substring(0, name.lastIndexOf('.')).equals(own);
      if (samePackage || updated.contains(line)) {
        continue;
      }
      int at = updated.indexOf("import ");
      if (at < 0) {
        at = updated.indexOf('\n', updated.indexOf("package ")) + 1;
        updated = updated.substring(0, at) + "\n" + line + "\n" + updated.substring(at);
      } else {
        updated = updated.substring(0, at) + line + "\n" + updated.substring(at);
      }
    }
    return updated;
  }
}
