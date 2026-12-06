package tools;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.stream.Stream;

public final class NewAuto {
  private static final Path AUTOS = SourceEdit.ROBOT_SOURCES.resolve("commands/auto/Autos.java");
  private static final Path ROBOT = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");
  private static final Path PATHS = Path.of("src/main/deploy/pathplanner/paths");

  private final BufferedReader in = new BufferedReader(new InputStreamReader(System.in));
  private final List<String> code = new ArrayList<>();
  private final List<String> summary = new ArrayList<>();

  public static void main(String[] args) {
    new NewAuto().run();
  }

  private void run() {
    System.out.println("New autonomous routine. Press Enter to accept a [default].\n");

    String name = askName();
    askStartPose();

    while (true) {
      System.out.println();
      int step =
          choose(
              "Add a step",
              "follow a path",
              "drive to a pose",
              "drive to the hub",
              "aim at the hub",
              "shoot",
              "wait",
              "start something in the background",
              "stop something",
              "done");
      switch (step) {
        case 1 -> {
          String path = choosePath();
          drive("follow " + path, "commands.drive.followPath(\"" + path + "\")", 15);
        }
        case 2 -> drivePose();
        case 3 -> drive("drive to the hub", "commands.driveToHub()", 3);
        case 4 -> add("aim at the hub", "aimAtHub(auto);");
        case 5 -> shoot();
        case 6 -> {
          double seconds = askNumber("Seconds", 1.0);
          add("wait " + seconds + " s", "auto.pause(" + seconds + ");");
        }
        case 7 -> background();
        case 8 -> stop();
        default -> {
          finish(name);
          return;
        }
      }
    }
  }

  private void add(String description, String... lines) {
    summary.add(description);
    code.addAll(List.of(lines));
  }

  private String askName() {
    while (true) {
      String name =
          ask("Name (letters and digits, for example ThreeCycle)", "").replaceAll("\\s", "");
      if (!name.matches("[A-Za-z][A-Za-z0-9]*")) {
        System.out.println("  That is not a usable name.");
      } else if (read(AUTOS).contains(" " + SourceEdit.lowerFirst(name) + "()")) {
        System.out.println("  Autos.java already has " + SourceEdit.lowerFirst(name) + "().");
      } else {
        return Character.toUpperCase(name.charAt(0)) + name.substring(1);
      }
    }
  }

  private void askStartPose() {
    int start =
        choose(
            "Where does the robot start",
            "A side (sets the pose)",
            "B side (sets the pose)",
            "center (sets the pose)",
            "wherever it is (keeps the current pose)");
    String[] poses = {"startAside", "startBside", "center"};
    if (start <= poses.length) {
      add("start at " + poses[start - 1], "drive.setPose(" + poses[start - 1] + ".get());");
    }
  }

  private String choosePath() {
    List<String> paths;
    try (Stream<Path> files = Files.list(PATHS)) {
      paths =
          files
              .map(file -> file.getFileName().toString())
              .filter(file -> file.endsWith(".path"))
              .map(file -> file.substring(0, file.length() - ".path".length()))
              .sorted()
              .toList();
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
    if (paths.isEmpty()) {
      SourceEdit.fail("There are no paths in " + PATHS);
    }
    return paths.get(choose("Which path", paths.toArray(String[]::new)) - 1);
  }

  private void drivePose() {
    System.out.println("  Pose on the BLUE side; it is flipped automatically on red.");
    double x = askNumber("X in meters", 0.0);
    double y = askNumber("Y in meters", 0.0);
    double degrees = askNumber("Heading in degrees", 0.0);
    drive(
        "drive to (" + x + ", " + y + ", " + degrees + " deg)",
        "driveTo(new Pose2d(" + x + ", " + y + ", Rotation2d.fromDegrees(" + degrees + ")))",
        5);
  }

  private void drive(String description, String command, double defaultTimeout) {
    double timeout = askNumber("Give up after how many seconds", defaultTimeout);
    boolean intake = askYesNo("Run the intake while driving", false);
    if (intake) {
      add(
          description + ", intaking",
          "auto.runWhile(" + command + ", " + timeout + ", commands.intake.extendAndIntake());");
    } else {
      add(description, "auto.run(" + command + ", " + timeout + ");");
    }
  }

  private void shoot() {
    double seconds = askNumber("Shoot for how many seconds", 1.6);
    add(
        "shoot for " + seconds + " s, then stop",
        "auto.run(shootWhileAiming(0.4, 0.4), " + seconds + ");",
        "auto.run(commands.stopShootingAuto(), 0.1);");
  }

  private void background() {
    int choice =
        choose(
            "Start what (it keeps running while the next steps happen)",
            "intake",
            "shooter, at the speed for the hub distance",
            "shooter, at a fixed RPM");
    switch (choice) {
      case 1 -> add("start the intake", "auto.start(commands.intake.extendAndIntake());");
      case 2 -> add("spin up for the hub", "auto.start(spinUpForHub());");
      default -> {
        double rpm = askNumber("RPM", 1200);
        add("spin up to " + rpm + " RPM", "auto.start(commands.shooter.spinUp(" + rpm + "));");
      }
    }
  }

  private void stop() {
    int choice = choose("Stop what", "intake rollers", "shooter and indexer");
    if (choice == 1) {
      add("stop the intake rollers", "auto.run(commands.intake.stopRollers(), 0.05);");
    } else {
      add("stop shooting", "auto.run(commands.stopShootingAuto(), 0.1);");
    }
  }

  private void finish(String name) {
    if (code.isEmpty()) {
      SourceEdit.fail("The routine has no steps, so nothing was written.");
    }
    String method = SourceEdit.lowerFirst(name);

    StringBuilder source = new StringBuilder();
    source.append("\n  public Command ").append(method).append("() {\n");
    source.append("    return routine(\n        \"").append(name).append("\",\n");
    source.append("        auto -> {\n");
    code.forEach(line -> source.append("          ").append(line).append('\n'));
    source.append("        });\n  }\n");

    SourceEdit edit = SourceEdit.begin();
    edit.appendToClass(AUTOS, source.toString());
    edit.insertAfter(
        ROBOT,
        "Autos autos = new Autos(drive, commands);\n",
        "    addCommandOpMode(\"" + name + "\", \"Tool Autos\", autos::" + method + ");\n");
    if (!edit.ok()) {
      System.out.println("\nNothing was changed, because:");
      edit.problems().forEach(problem -> System.out.println("  " + problem));
      System.out.println("\nHere is the routine to paste into Autos.java:\n" + source);
      System.exit(1);
    }
    edit.save();

    System.out.println("\nAdded " + method + "() to Autos.java:");
    for (int i = 0; i < summary.size(); i++) {
      System.out.println("  " + (i + 1) + ". " + summary.get(i));
    }
    System.out.println(
        "It appears on the driver station as \"" + name + "\" under \"Tool Autos\".");
  }

  private String ask(String question, String defaultAnswer) {
    System.out.print(question + (defaultAnswer.isEmpty() ? "" : " [" + defaultAnswer + "]") + ": ");
    System.out.flush();
    try {
      String line = in.readLine();
      if (line == null) {
        SourceEdit.fail("No more input. Nothing was written.");
      }
      return line.isBlank() ? defaultAnswer : line.strip();
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }

  private double askNumber(String question, double defaultAnswer) {
    while (true) {
      try {
        return Double.parseDouble(ask("  " + question, Double.toString(defaultAnswer)));
      } catch (NumberFormatException e) {
        System.out.println("  Type a number.");
      }
    }
  }

  private boolean askYesNo(String question, boolean defaultAnswer) {
    String answer = ask("  " + question + " (y/n)", defaultAnswer ? "y" : "n").toLowerCase();
    return answer.startsWith("y");
  }

  private int choose(String question, String... options) {
    System.out.println(question + ":");
    for (int i = 0; i < options.length; i++) {
      System.out.println("  " + (i + 1) + ") " + options[i]);
    }
    while (true) {
      try {
        int choice = Integer.parseInt(ask("  Number", ""));
        if (choice >= 1 && choice <= options.length) {
          return choice;
        }
      } catch (NumberFormatException e) {
      }
      System.out.println("  Type a number from 1 to " + options.length + ".");
    }
  }

  private static String read(Path file) {
    try {
      return Files.readString(file);
    } catch (IOException e) {
      throw new UncheckedIOException(e);
    }
  }
}
