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

final class SourceEdit {
  static final Path ROBOT_SOURCES = Path.of("src/main/java/first/robot");
  static final Path TEST_SOURCES = Path.of("src/test/java/first/robot");

  private final Map<Path, String> contents = new LinkedHashMap<>();
  private final List<String> problems = new ArrayList<>();

  private String read(Path file) {
    return contents.computeIfAbsent(
        file,
        f -> {
          try {
            return Files.readString(f);
          } catch (IOException e) {
            throw new UncheckedIOException(e);
          }
        });
  }

  String text(Path file) {
    return read(file);
  }

  private void missing(Path file, String what) {
    problems.add(file + ": could not find " + what);
  }

  void insertBefore(Path file, String anchor, String text) {
    String content = read(file);
    int index = content.indexOf(anchor);
    if (index < 0) {
      missing(file, "\"" + anchor.strip() + "\"");
      return;
    }
    contents.put(file, content.substring(0, index) + text + content.substring(index));
  }

  void insertAfter(Path file, String anchor, String text) {
    String content = read(file);
    int index = content.indexOf(anchor);
    if (index < 0) {
      missing(file, "\"" + anchor.strip() + "\"");
      return;
    }
    int end = index + anchor.length();
    contents.put(file, content.substring(0, end) + text + content.substring(end));
  }

  void appendToClass(Path file, String text) {
    String content = read(file);
    int index = content.lastIndexOf('}');
    if (index < 0) {
      missing(file, "the end of the class");
      return;
    }
    contents.put(file, content.substring(0, index) + text + content.substring(index));
  }

  void addImport(Path file, String className) {
    String line = "import " + className + ";\n";
    if (!read(file).contains(line)) {
      insertAfter(file, ";\n\n", line);
    }
  }

  void replaceEach(Path file, String regex, int expectedMatches, String... replacements) {
    String content = read(file);
    Matcher matcher = Pattern.compile(regex, Pattern.DOTALL | Pattern.MULTILINE).matcher(content);
    StringBuilder result = new StringBuilder();
    int count = 0;
    while (matcher.find()) {
      String replacement = replacements[Math.min(count, replacements.length - 1)];
      matcher.appendReplacement(result, replacement);
      count++;
    }
    matcher.appendTail(result);
    if (count != expectedMatches) {
      missing(file, expectedMatches + " place(s) matching /" + regex + "/ (found " + count + ")");
      return;
    }
    contents.put(file, result.toString());
  }

  boolean ok() {
    return problems.isEmpty();
  }

  List<String> problems() {
    return problems;
  }

  void save() {
    contents.forEach(SourceEdit::write);
  }

  static void write(Path file, String content) {
    try {
      Files.createDirectories(file.getParent());
      Files.writeString(file, content);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  static Map<String, String> arguments(String[] args) {
    Map<String, String> result = new LinkedHashMap<>();
    for (String arg : args) {
      int equals = arg.indexOf('=');
      if (equals > 0) {
        result.put(arg.substring(0, equals), arg.substring(equals + 1).strip());
      }
    }
    return result;
  }

  static void fail(String message) {
    System.err.println("ERROR: " + message);
    System.exit(1);
  }

  static String upperSnake(String camelCase) {
    return camelCase.replaceAll("([a-z0-9])([A-Z])", "$1_$2").toUpperCase();
  }

  static String lowerFirst(String name) {
    return Character.toLowerCase(name.charAt(0)) + name.substring(1);
  }

  private SourceEdit() {}

  static SourceEdit begin() {
    return new SourceEdit();
  }
}
