package tools;

import com.sun.net.httpserver.HttpExchange;
import com.sun.net.httpserver.HttpServer;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.URI;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.SecureRandom;
import java.util.ArrayList;
import java.util.HexFormat;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

public final class Studio {
  private static final int DEFAULT_PORT = 5467;
  private static final Path PAGE = Path.of("src/tools/resources/studio/index.html");
  private static final Path SCHEMATIC = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
  private static final List<String> ROBOTS = List.of("comp2026", "comp2025", "briefcase");

  private static final Pattern DECLARATION =
      Pattern.compile("^(\\s*public static )(final )?([\\w.<>\\[\\]]+) (\\w+) =(.*)$");
  private static final Pattern NUMBER = Pattern.compile("-?\\d+(\\.\\d+)?");
  private static final Pattern MEASURE = Pattern.compile("(\\w+)\\.of\\((-?\\d+(\\.\\d+)?)\\)");
  private static final Pattern CAN_ID =
      Pattern.compile(
          "^(\\s*public static final int (\\w+)_CAN_ID = forRobot\\()(\\d+), (\\d+), (\\d+)(\\);)$");

  private final String token = randomToken();

  private Studio() {}

  public static void main(String[] args) throws IOException {
    Map<String, String> options = SourceEdit.arguments(args);
    int port = Integer.parseInt(options.getOrDefault("port", Integer.toString(DEFAULT_PORT)));
    if (!Files.exists(PAGE) || !Files.exists(SCHEMATIC)) {
      SourceEdit.fail("Run this from the robot project folder.");
    }
    new Studio().serve(port, !options.containsKey("noBrowser"));
  }

  private static String randomToken() {
    byte[] bytes = new byte[24];
    new SecureRandom().nextBytes(bytes);
    return HexFormat.of().formatHex(bytes);
  }

  private void serve(int port, boolean openBrowser) throws IOException {
    HttpServer server =
        HttpServer.create(new InetSocketAddress(InetAddress.getLoopbackAddress(), port), 0);
    server.createContext("/", this::handle);
    server.start();
    String url = "http://localhost:" + port + "/";
    System.out.println("Robot Studio is running at " + url);
    System.out.println("Press Ctrl+C to stop it.");
    if (openBrowser) {
      open(url);
    }
  }

  private static void open(String url) {
    try {
      if (java.awt.Desktop.isDesktopSupported()
          && java.awt.Desktop.getDesktop().isSupported(java.awt.Desktop.Action.BROWSE)) {
        java.awt.Desktop.getDesktop().browse(URI.create(url));
      }
    } catch (IOException | RuntimeException | Error e) {
      System.out.println("Open that address in a browser.");
    }
  }

  private void handle(HttpExchange exchange) throws IOException {
    try {
      String host = exchange.getRequestHeaders().getFirst("Host");
      if (host == null || !host.matches("(localhost|127\\.0\\.0\\.1)(:\\d+)?")) {
        send(exchange, 403, "text/plain", "Robot Studio only answers on localhost.");
        return;
      }
      String path = exchange.getRequestURI().getPath();
      if (path.equals("/")) {
        send(
            exchange,
            200,
            "text/html; charset=utf-8",
            Files.readString(PAGE).replace("{{TOKEN}}", token));
        return;
      }
      if (!path.startsWith("/api/")) {
        send(exchange, 404, "text/plain", "Not found");
        return;
      }
      if (!token.equals(exchange.getRequestHeaders().getFirst("X-Studio-Token"))) {
        send(exchange, 403, "text/plain", "Reload the page.");
        return;
      }
      String body = new String(exchange.getRequestBody().readAllBytes(), StandardCharsets.UTF_8);
      Object request = body.isBlank() ? Map.of() : StudioJson.parse(body);
      Object response =
          switch (path) {
            case "/api/state" -> state();
            case "/api/save" -> save(StudioJson.object(request));
            case "/api/can" -> saveCanIds(StudioJson.object(request));
            case "/api/add" -> addSettings(StudioJson.object(request));
            case "/api/mechanism" -> createMechanism(StudioJson.object(request));
            case "/api/sensor" -> addSensor(StudioJson.object(request));
            case "/api/field" -> StudioField.save(StudioJson.object(request));
            case "/api/field/add" -> StudioField.add(StudioJson.object(request));
            case "/api/binding/add" -> StudioBindings.add(StudioJson.object(request));
            case "/api/binding/remove" -> StudioBindings.remove(StudioJson.object(request));
            case "/api/led/create" -> StudioLeds.create();
            case "/api/led/add" -> StudioLeds.add(StudioJson.object(request));
            case "/api/led/change" -> StudioLeds.change(StudioJson.object(request));
            case "/api/command/preview" -> StudioCommandBuilder.preview(StudioJson.object(request));
            case "/api/command/create" -> StudioCommandBuilder.create(StudioJson.object(request));
            case "/api/command/remove" -> StudioCommandBuilder.remove(StudioJson.object(request));
            case "/api/event/bind" -> StudioPaths.bind(StudioJson.object(request));
            default -> throw new IllegalArgumentException("Unknown request " + path);
          };
      send(exchange, 200, "application/json", StudioJson.write(response));
    } catch (IllegalArgumentException e) {
      send(exchange, 400, "application/json", StudioJson.write(Map.of("error", e.getMessage())));
    } catch (RuntimeException e) {
      send(
          exchange,
          500,
          "application/json",
          StudioJson.write(Map.of("error", String.valueOf(e.getMessage()))));
    }
  }

  private static void send(HttpExchange exchange, int status, String type, String body)
      throws IOException {
    byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
    exchange.getResponseHeaders().set("Content-Type", type);
    exchange.getResponseHeaders().set("Cache-Control", "no-store");
    exchange.sendResponseHeaders(status, bytes.length);
    exchange.getResponseBody().write(bytes);
    exchange.close();
  }

  private static List<Path> constantsFiles() {
    try (Stream<Path> files = Files.walk(SourceEdit.ROBOT_SOURCES)) {
      return files
          .filter(file -> file.getFileName().toString().endsWith("Constants.java"))
          .sorted()
          .toList();
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  static String read(Path file) {
    try {
      return Files.readString(file).replace("\r\n", "\n");
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private static String fileId(Path file) {
    return SourceEdit.ROBOT_SOURCES.relativize(file).toString().replace('\\', '/');
  }

  private Map<String, Object> state() {
    List<Object> files = new ArrayList<>();
    for (Path file : constantsFiles()) {
      files.add(describe(file));
    }
    Map<String, Object> state = new LinkedHashMap<>();
    state.put("files", files);
    state.put("robots", ROBOTS);
    state.put("canIds", canIds());
    state.put("field", StudioField.state());
    state.put("bindings", StudioBindings.state());
    state.put("paths", StudioPaths.state());
    state.put("leds", StudioLeds.state());
    state.put("builder", StudioCommandBuilder.state());
    return state;
  }

  private static Map<String, Object> describe(Path file) {
    String[] lines = read(file).split("\n", -1);
    String className = file.getFileName().toString().replace(".java", "");
    String group =
        className.endsWith("Constants") && className.length() > "Constants".length()
            ? className.substring(0, className.length() - "Constants".length())
            : className;

    boolean classTunable = false;
    for (int i = 0; i < lines.length && !lines[i].contains(" class "); i++) {
      classTunable |= lines[i].strip().startsWith("@Tunable");
    }

    List<Object> settings = new ArrayList<>();
    for (int i = 0; i < lines.length; i++) {
      Matcher declaration = DECLARATION.matcher(lines[i]);
      if (!declaration.matches()) {
        continue;
      }
      boolean isFinal = declaration.group(2) != null;
      String type = declaration.group(3);
      StringBuilder expression = new StringBuilder(declaration.group(5).strip());
      boolean oneLine = lines[i].stripTrailing().endsWith(";");
      for (int next = i + 1; !oneLine && next < lines.length; next++) {
        expression.append(' ').append(lines[next].strip());
        if (lines[next].stripTrailing().endsWith(";")) {
          break;
        }
      }
      String value = expression.toString();
      if (value.endsWith(";")) {
        value = value.substring(0, value.length() - 1);
      }
      boolean fieldTunable = i > 0 && lines[i - 1].strip().startsWith("@Tunable");

      Map<String, Object> setting = new LinkedHashMap<>();
      setting.put("name", declaration.group(4));
      setting.put("type", type);
      setting.put("line", i + 1);
      setting.put("live", !isFinal && (classTunable || fieldTunable));
      Matcher measure = MEASURE.matcher(value);
      if (oneLine && isPlainValue(type, value)) {
        setting.put("kind", type.equals("boolean") ? "boolean" : "number");
        setting.put("value", value);
      } else if (oneLine && measure.matches()) {
        setting.put("kind", "number");
        setting.put("value", measure.group(2));
        setting.put("unit", measure.group(1));
      } else {
        setting.put("kind", "code");
        setting.put("value", value);
      }
      settings.add(setting);
    }

    Map<String, Object> described = new LinkedHashMap<>();
    described.put("id", fileId(file));
    described.put("className", className);
    described.put("group", group);
    described.put("folder", file.getParent().getFileName().toString());
    described.put("settings", settings);
    return described;
  }

  private static boolean isPlainValue(String type, String value) {
    return switch (type) {
      case "boolean" -> value.equals("true") || value.equals("false");
      case "int" -> value.matches("-?\\d+");
      case "double" -> NUMBER.matcher(value).matches();
      default -> false;
    };
  }

  private static Path constantsFile(String id) {
    for (Path file : constantsFiles()) {
      if (fileId(file).equals(id)) {
        return file;
      }
    }
    throw new IllegalArgumentException("No constants file called " + id);
  }

  private Map<String, Object> save(Map<String, Object> request) {
    Path file = constantsFile(StudioJson.string(request.get("file")));
    Map<String, Object> changes = StudioJson.object(request.get("changes"));
    boolean apply = Boolean.TRUE.equals(request.get("apply"));

    String[] lines = read(file).split("\n", -1);
    List<Object> diff = new ArrayList<>();
    for (Map.Entry<String, Object> change : changes.entrySet()) {
      String wanted = StudioJson.string(change.getValue()).strip();
      int index = lineOf(lines, change.getKey());
      Matcher declaration = DECLARATION.matcher(lines[index]);
      declaration.matches();
      String type = declaration.group(3);
      String current = declaration.group(5).strip();
      if (!current.endsWith(";")) {
        throw new IllegalArgumentException(change.getKey() + " cannot be edited here");
      }
      current = current.substring(0, current.length() - 1);

      String replacement;
      Matcher measure = MEASURE.matcher(current);
      if (isPlainValue(type, current)) {
        replacement = literal(type, wanted, change.getKey());
      } else if (measure.matches()) {
        replacement = measure.group(1) + ".of(" + literal("double", wanted, change.getKey()) + ")";
      } else {
        throw new IllegalArgumentException(change.getKey() + " cannot be edited here");
      }
      if (replacement.equals(current)) {
        continue;
      }
      String before = lines[index];
      lines[index] =
          declaration.group(1)
              + (declaration.group(2) == null ? "" : declaration.group(2))
              + type
              + " "
              + declaration.group(4)
              + " = "
              + replacement
              + ";";
      diff.add(diffLine(index + 1, before, lines[index]));
    }
    if (apply && !diff.isEmpty()) {
      SourceEdit.write(file, String.join("\n", lines));
    }
    return result(fileId(file), diff, apply);
  }

  private static final Map<String, String> ADDABLE =
      Map.of(
          "DEADBAND", "0.1",
          "TRANSLATION_EXPONENT", "2.0",
          "ROTATION_EXPONENT", "2.0",
          "TRANSLATION_SPEED_SCALE", "1.0",
          "ROTATION_SPEED_SCALE", "1.0");

  private Map<String, Object> addSettings(Map<String, Object> request) {
    Path file = constantsFile(StudioJson.string(request.get("file")));
    List<String> lines = new ArrayList<>(List.of(read(file).split("\n", -1)));
    List<String> added = new ArrayList<>();
    for (Object item : StudioJson.list(request.get("names"))) {
      String name = StudioJson.string(item);
      if (!ADDABLE.containsKey(name)) {
        throw new IllegalArgumentException(name + " cannot be added from here");
      }
      boolean declared =
          lines.stream()
              .map(DECLARATION::matcher)
              .anyMatch(declaration -> declaration.matches() && declaration.group(4).equals(name));
      if (declared) {
        throw new IllegalArgumentException(
            name + " already exists but is not a plain number; edit it in the file");
      }
      added.add("  public static double " + name + " = " + ADDABLE.get(name) + ";");
    }
    if (added.isEmpty()) {
      throw new IllegalArgumentException("Nothing to add");
    }
    int at = -1;
    for (int i = lines.size() - 1; i >= 0 && at < 0; i--) {
      String line = lines.get(i).strip();
      if (line.startsWith("private ") && line.contains("()")) {
        at = i;
      }
    }
    for (int i = lines.size() - 1; i >= 0 && at < 0; i--) {
      if (lines.get(i).strip().equals("}")) {
        at = i;
      }
    }
    if (at < 0) {
      throw new IllegalArgumentException("Could not find where to add settings in " + file);
    }
    added.add("");
    lines.addAll(at, added);
    SourceEdit.write(file, String.join("\n", lines));
    Map<String, Object> result = new LinkedHashMap<>();
    result.put("file", fileId(file));
    result.put("added", new ArrayList<Object>(added.subList(0, added.size() - 1)));
    return result;
  }

  private static int lineOf(String[] lines, String name) {
    for (int i = 0; i < lines.length; i++) {
      Matcher declaration = DECLARATION.matcher(lines[i]);
      if (declaration.matches() && declaration.group(4).equals(name)) {
        return i;
      }
    }
    throw new IllegalArgumentException("No setting called " + name);
  }

  private static String literal(String type, String wanted, String name) {
    switch (type) {
      case "boolean" -> {
        if (wanted.equals("true") || wanted.equals("false")) {
          return wanted;
        }
      }
      case "int" -> {
        if (wanted.matches("-?\\d{1,9}")) {
          return Integer.toString(Integer.parseInt(wanted));
        }
      }
      default -> {
        if (wanted.matches("-?\\d{1,12}(\\.\\d{1,12})?")) {
          return wanted.contains(".") ? wanted : wanted + ".0";
        }
      }
    }
    throw new IllegalArgumentException(
        "\"" + wanted + "\" is not a valid " + type + " for " + name);
  }

  static Map<String, Object> diffLine(int line, String before, String after) {
    Map<String, Object> entry = new LinkedHashMap<>();
    entry.put("line", line);
    entry.put("before", before.strip());
    entry.put("after", after.strip());
    return entry;
  }

  static Map<String, Object> result(String file, List<Object> diff, boolean applied) {
    Map<String, Object> result = new LinkedHashMap<>();
    result.put("file", file);
    result.put("diff", diff);
    result.put("saved", applied && !diff.isEmpty());
    return result;
  }

  private static List<Object> canIds() {
    List<Object> devices = new ArrayList<>();
    for (String line : read(SCHEMATIC).split("\n", -1)) {
      Matcher device = CAN_ID.matcher(line);
      if (device.matches()) {
        Map<String, Object> entry = new LinkedHashMap<>();
        entry.put("name", device.group(2));
        entry.put(
            "ids",
            List.of(
                Integer.parseInt(device.group(3)),
                Integer.parseInt(device.group(4)),
                Integer.parseInt(device.group(5))));
        devices.add(entry);
      }
    }
    return devices;
  }

  private Map<String, Object> saveCanIds(Map<String, Object> request) {
    Map<String, Object> changes = StudioJson.object(request.get("changes"));
    boolean apply = Boolean.TRUE.equals(request.get("apply"));

    String[] lines = read(SCHEMATIC).split("\n", -1);
    List<Object> diff = new ArrayList<>();
    for (Map.Entry<String, Object> change : changes.entrySet()) {
      List<Object> ids = StudioJson.list(change.getValue());
      if (ids.size() != ROBOTS.size()) {
        throw new IllegalArgumentException(change.getKey() + " needs one ID per robot");
      }
      StringBuilder joined = new StringBuilder();
      for (Object id : ids) {
        String text = StudioJson.string(id).strip();
        if (!text.matches("\\d{1,2}") || Integer.parseInt(text) > 62) {
          throw new IllegalArgumentException(
              "CAN IDs go from 0 to 62 (0 means the robot has no such device): " + text);
        }
        joined.append(joined.isEmpty() ? "" : ", ").append(Integer.parseInt(text));
      }
      boolean found = false;
      for (int i = 0; i < lines.length; i++) {
        Matcher device = CAN_ID.matcher(lines[i]);
        if (device.matches() && device.group(2).equals(change.getKey())) {
          String after = device.group(1) + joined + device.group(6);
          if (!after.equals(lines[i])) {
            diff.add(diffLine(i + 1, lines[i], after));
            lines[i] = after;
          }
          found = true;
        }
      }
      if (!found) {
        throw new IllegalArgumentException("No device called " + change.getKey());
      }
    }
    if (apply && !diff.isEmpty()) {
      SourceEdit.write(SCHEMATIC, String.join("\n", lines));
    }
    return result("Schematic.java", diff, apply);
  }

  private Map<String, Object> createMechanism(Map<String, Object> request) {
    String name = StudioJson.string(request.get("name")).replaceAll("\\s", "");
    String motor = StudioJson.string(request.get("motor"));
    String control = StudioJson.string(request.get("control"));
    String feedforward =
        request.get("feedforward") == null ? "none" : StudioJson.string(request.get("feedforward"));
    String motors = StudioJson.string(request.get("motors"));
    String gearRatio =
        request.get("gearRatio") == null
            ? "1"
            : StudioJson.string(request.get("gearRatio")).strip();
    if (!gearRatio.matches("\\d{1,4}(\\.\\d{1,6})?")) {
      throw new IllegalArgumentException("The gear ratio must be a number such as 12.5");
    }
    String slewRate =
        request.get("slewRate") == null ? "0" : StudioJson.string(request.get("slewRate")).strip();
    if (slewRate.isEmpty()) {
      slewRate = "0";
    }
    if (!slewRate.matches("\\d{1,4}(\\.\\d{1,6})?")) {
      throw new IllegalArgumentException(
          "The voltage ramp must be a number of volts per second such as 24, or 0 for none");
    }
    if (!name.matches("[A-Za-z][A-Za-z0-9]*")
        || !motor.matches("sparkmax|talonfx")
        || !control.matches("voltage|position|velocity")
        || !feedforward.matches("none|simple|elevator")
        || !motors.matches("[1-4]")) {
      throw new IllegalArgumentException(
          "Give a name made of letters and digits, a motor type, a control mode, a feedforward"
              + " type and 1 to 4 motors.");
    }
    return runTool(
        "tools.NewSubsystem",
        "subsystem=" + name,
        "motor=" + motor,
        "control=" + control,
        "feedforward=" + feedforward,
        "motors=" + motors,
        "gearRatio=" + gearRatio,
        "slewRate=" + slewRate);
  }

  private Map<String, Object> addSensor(Map<String, Object> request) {
    String subsystem = StudioJson.string(request.get("subsystem"));
    String sensor = StudioJson.string(request.get("sensor")).replaceAll("\\s", "");
    String type = StudioJson.string(request.get("type"));
    String channel = StudioJson.string(request.get("channel")).strip();
    if (!subsystem.matches("[A-Za-z][A-Za-z0-9]*")
        || !sensor.matches("[A-Za-z][A-Za-z0-9]*")
        || !type.matches("digital|analog")
        || !channel.matches("\\d{1,2}")) {
      throw new IllegalArgumentException(
          "Pick a mechanism, give the sensor a name made of letters and digits, and a port"
              + " number.");
    }
    return runTool(
        "tools.AddSensor",
        "subsystem=" + subsystem,
        "sensor=" + sensor,
        "type=" + type,
        "channel=" + channel);
  }

  private static Map<String, Object> runTool(String mainClass, String... arguments) {
    List<String> command = new ArrayList<>();
    command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
    command.add("-cp");
    command.add(System.getProperty("java.class.path"));
    command.add(mainClass);
    command.addAll(List.of(arguments));
    Map<String, Object> result = new LinkedHashMap<>();
    try {
      Process process = new ProcessBuilder(command).redirectErrorStream(true).start();
      String output = new String(process.getInputStream().readAllBytes(), StandardCharsets.UTF_8);
      boolean finished = process.waitFor(60, TimeUnit.SECONDS);
      result.put("ok", finished && process.exitValue() == 0);
      result.put(
          "output",
          output
              .lines()
              .filter(line -> !line.startsWith("Picked up "))
              .collect(java.util.stream.Collectors.joining("\n"))
              .strip());
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    } catch (InterruptedException e) {
      Thread.currentThread().interrupt();
      throw new IllegalStateException("Interrupted while running " + mainClass);
    }
    return result;
  }
}
