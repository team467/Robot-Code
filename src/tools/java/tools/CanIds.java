package tools;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public final class CanIds {
  private static final Path SCHEMATIC = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
  private static final List<String> ROBOTS = List.of("comp2026", "comp2025", "briefcase");
  private static final String SUFFIX = "_CAN_ID";
  private static final Pattern DEVICE =
      Pattern.compile(
          "public static final int (\\w+)" + SUFFIX + " = forRobot\\((\\d+), (\\d+), (\\d+)\\);");

  private record Device(String name, int[] ids) {}

  public static void main(String[] args) {
    Map<String, String> options = SourceEdit.arguments(args);
    if (options.containsKey("add")) {
      add(options.get("add"), options.getOrDefault("ids", "0,0,0"));
    } else if (options.containsKey("device")) {
      change(options.get("device"), options.get("robot"), options.get("id"));
    }
    print(read(SourceEdit.begin().text(SCHEMATIC)));
  }

  private static List<Device> read(String schematic) {
    List<Device> devices = new ArrayList<>();
    Matcher matcher = DEVICE.matcher(schematic);
    while (matcher.find()) {
      int[] ids = new int[ROBOTS.size()];
      for (int robot = 0; robot < ids.length; robot++) {
        ids[robot] = Integer.parseInt(matcher.group(robot + 2));
      }
      devices.add(new Device(matcher.group(1), ids));
    }
    return devices;
  }

  private static String deviceName(String name) {
    String upper = SourceEdit.upperSnake(name.strip()).replace(' ', '_');
    return upper.endsWith(SUFFIX) ? upper.substring(0, upper.length() - SUFFIX.length()) : upper;
  }

  private static int parseId(String text) {
    try {
      int id = Integer.parseInt(text.strip());
      if (id < 0 || id > 62) {
        SourceEdit.fail("CAN IDs go from 0 to 62 (0 means the robot has no such device): " + id);
      }
      return id;
    } catch (NumberFormatException e) {
      SourceEdit.fail("\"" + text + "\" is not a number");
      return 0;
    }
  }

  private static void change(String device, String robot, String idText) {
    if (robot == null || idText == null) {
      SourceEdit.fail("Changing an ID needs -Pdevice=NAME -Probot=" + ROBOTS + " -Pid=NUMBER");
    }
    String name = deviceName(device);
    int column = ROBOTS.indexOf(robot.strip());
    if (column < 0) {
      SourceEdit.fail("Unknown robot \"" + robot + "\". Use one of " + ROBOTS);
    }
    int id = parseId(idText);

    SourceEdit edit = SourceEdit.begin();
    Device current =
        read(edit.text(SCHEMATIC)).stream()
            .filter(d -> d.name().equals(name))
            .findFirst()
            .orElse(null);
    if (current == null) {
      SourceEdit.fail("No device called " + name + ". Run the list task to see the names.");
    }
    int[] ids = current.ids().clone();
    int before = ids[column];
    ids[column] = id;
    edit.replaceEach(
        SCHEMATIC,
        "(public static final int " + name + SUFFIX + " = )forRobot\\([^)]*\\);",
        1,
        "$1" + forRobot(ids));
    save(edit);
    System.out.println(name + " on " + robot + ": " + before + " -> " + id + "\n");
  }

  private static void add(String device, String idsText) {
    String name = deviceName(device);
    if (!name.matches("[A-Z][A-Z0-9_]*")) {
      SourceEdit.fail("\"" + device + "\" is not a usable device name");
    }
    String[] parts = idsText.split(",");
    if (parts.length != ROBOTS.size()) {
      SourceEdit.fail("Give one ID per robot, in the order " + ROBOTS + ", for example 40,0,0");
    }
    int[] ids = new int[parts.length];
    for (int i = 0; i < parts.length; i++) {
      ids[i] = parseId(parts[i]);
    }

    SourceEdit edit = SourceEdit.begin();
    if (read(edit.text(SCHEMATIC)).stream().anyMatch(d -> d.name().equals(name))) {
      SourceEdit.fail(name + " already exists");
    }
    edit.insertBefore(
        SCHEMATIC,
        "\n  private static int forRobot(",
        "  public static final int " + name + SUFFIX + " = " + forRobot(ids) + "\n");
    save(edit);
    System.out.println("Added " + name + "\n");
  }

  private static String forRobot(int[] ids) {
    return "forRobot(" + ids[0] + ", " + ids[1] + ", " + ids[2] + ");";
  }

  private static void save(SourceEdit edit) {
    if (!edit.ok()) {
      SourceEdit.fail("Schematic.java is not laid out as expected:\n  " + edit.problems());
    }
    edit.save();
  }

  private static void print(List<Device> devices) {
    int width = devices.stream().mapToInt(d -> d.name().length()).max().orElse(10);
    String format = "%-" + width + "s  %9s  %9s  %9s%n";
    System.out.printf(format, "Device", ROBOTS.get(0), ROBOTS.get(1), ROBOTS.get(2));
    for (Device device : devices) {
      System.out.printf(
          format,
          device.name(),
          show(device.ids()[0]),
          show(device.ids()[1]),
          show(device.ids()[2]));
    }

    List<String> warnings = new ArrayList<>();
    for (int robot = 0; robot < ROBOTS.size(); robot++) {
      Map<Integer, List<String>> byId = new LinkedHashMap<>();
      for (Device device : devices) {
        if (device.ids()[robot] != 0) {
          byId.computeIfAbsent(device.ids()[robot], id -> new ArrayList<>()).add(device.name());
        }
      }
      for (var entry : byId.entrySet()) {
        if (entry.getValue().size() > 1) {
          warnings.add(
              ROBOTS.get(robot) + ": ID " + entry.getKey() + " is used by " + entry.getValue());
        }
      }
    }
    System.out.println();
    if (warnings.isEmpty()) {
      System.out.println("No ID is used twice on the same robot.");
    } else {
      System.out.println("WARNING: the same ID is used more than once.");
      System.out.println(
          "That is only fine for devices of different types (a motor and a CANcoder).");
      warnings.forEach(warning -> System.out.println("  " + warning));
    }
  }

  private static String show(int id) {
    return id == 0 ? "-" : Integer.toString(id);
  }

  private CanIds() {}
}
