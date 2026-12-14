package tools;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Map;

public final class AddSensor {
  private AddSensor() {}

  public static void main(String[] args) {
    Map<String, String> options = SourceEdit.arguments(args);
    String name = options.getOrDefault("subsystem", "").replaceAll("\\s", "");
    if (!name.matches("[A-Za-z][A-Za-z0-9]*")) {
      SourceEdit.fail("Say which subsystem gets the sensor: -Psubsystem=Intake");
    }
    name = Character.toUpperCase(name.charAt(0)) + name.substring(1);

    String sensor = options.getOrDefault("sensor", "").replaceAll("\\s", "");
    if (!sensor.matches("[A-Za-z][A-Za-z0-9]*")) {
      SourceEdit.fail("Give the sensor a name made of letters and digits: -Psensor=BeamBreak");
    }
    sensor = Character.toUpperCase(sensor.charAt(0)) + sensor.substring(1);

    String type = options.getOrDefault("type", "digital").toLowerCase().strip();
    if (!type.matches("digital|analog")) {
      SourceEdit.fail("type must be digital or analog, not \"" + type + "\"");
    }
    boolean analog = type.equals("analog");

    String channel = options.getOrDefault("channel", "0").strip();
    if (!channel.matches("\\d{1,2}")) {
      SourceEdit.fail("channel must be a port number, not \"" + channel + "\"");
    }

    Path folder = SourceEdit.ROBOT_SOURCES.resolve("mechanisms").resolve(name.toLowerCase());
    Path io = folder.resolve(name + "IO.java");
    Path mechanism = folder.resolve(name + ".java");
    if (!Files.exists(io) || !Files.exists(mechanism)) {
      SourceEdit.fail("There is no subsystem called " + name + " in " + folder);
    }

    String field = SourceEdit.lowerFirst(sensor) + (analog ? "Volts" : "");
    String device = SourceEdit.lowerFirst(sensor) + "Sensor";
    String port =
        SourceEdit.upperSnake(name)
            + "_"
            + SourceEdit.upperSnake(sensor)
            + (analog ? "_ANALOG" : "_DIO");
    String javaType = analog ? "double" : "boolean";
    String initial = analog ? "0.0" : "false";
    String hardware = analog ? "AnalogInput" : "DigitalInput";
    String read = analog ? "getVoltage()" : "get()";

    SourceEdit edit = SourceEdit.begin();
    if (edit.has(io, " " + field + " = ") || edit.has(mechanism, " " + field + "()")) {
      SourceEdit.fail(name + " already has something called " + field);
    }

    String inputs = "class " + name + "IOInputs {\n";
    String update = "public void updateInputs(" + name + "IOInputs inputs) {\n";
    edit.insertAfter(io, inputs, "    public " + javaType + " " + field + " = " + initial + ";\n");
    edit.insertAfter(
        io,
        "class Real implements " + name + "IO {\n",
        "    private final "
            + hardware
            + " "
            + device
            + " = new "
            + hardware
            + "(Schematic."
            + port
            + ");\n");
    edit.insertAfterWithin(
        io,
        "class Real implements " + name + "IO {\n",
        update,
        "      inputs." + field + " = " + device + "." + read + ";\n");
    String sim = "class Sim implements " + name + "IO {\n";
    if (edit.has(io, sim)) {
      edit.insertAfter(io, sim, "    public " + javaType + " " + field + " = " + initial + ";\n");
      edit.insertAfterWithin(io, sim, update, "      inputs." + field + " = " + field + ";\n");
    }
    edit.addImport(io, "org.wpilib.hardware.discrete." + hardware);
    edit.addImport(io, "first.robot.Schematic");

    String getter =
        "\n  public " + javaType + " " + field + "() {\n    return inputs." + field + ";\n  }\n";
    if (edit.has(mechanism, "\n  @Override\n  public boolean atRequestedState()")) {
      edit.insertBefore(mechanism, "\n  @Override\n  public boolean atRequestedState()", getter);
    } else if (edit.has(mechanism, "\n  public static class Commands")) {
      edit.insertBefore(mechanism, "\n  public static class Commands", getter);
    } else {
      edit.appendToClass(mechanism, getter);
    }

    Path schematic = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
    edit.insertBefore(
        schematic,
        "\n  private static int forRobot(",
        "  public static final int "
            + port
            + " = forRobot("
            + channel
            + ", "
            + channel
            + ", "
            + channel
            + ");\n");

    if (!edit.ok()) {
      System.out.println("Nothing was changed, because " + name + " is not laid out as expected:");
      edit.problems().forEach(problem -> System.out.println("  " + problem));
      System.exit(1);
    }
    edit.save();

    String lower = SourceEdit.lowerFirst(name);
    System.out.println(
        "Added the " + type + " sensor " + sensor + " to " + name + " on port " + channel + ".");
    System.out.println("\nNext:");
    System.out.println("  1. Check the port in Schematic.java (" + port + ")");
    System.out.println("  2. Read it in a command with " + lower + "." + field + "()");
    if (!analog) {
      System.out.println(
          "  3. Many switches read false when pressed; check which way yours reads on the"
              + " dashboard before relying on it.");
    }
  }
}
