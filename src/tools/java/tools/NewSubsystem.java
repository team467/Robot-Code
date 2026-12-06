package tools;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.Map;

public final class NewSubsystem {
  private final String name;
  private final String field;
  private final String constant;
  private final String pkg;
  private final boolean talon;
  private final boolean position;

  private NewSubsystem(String name, boolean talon, boolean position) {
    this.name = name;
    this.field = SourceEdit.lowerFirst(name);
    this.constant = SourceEdit.upperSnake(name);
    this.pkg = name.toLowerCase();
    this.talon = talon;
    this.position = position;
  }

  public static void main(String[] args) {
    Map<String, String> options = SourceEdit.arguments(args);
    String name = options.getOrDefault("subsystem", "").replaceAll("\\s", "");
    if (!name.matches("[A-Za-z][A-Za-z0-9]*")) {
      SourceEdit.fail("Give the subsystem a name made of letters and digits: -Psubsystem=Climber");
    }
    name = Character.toUpperCase(name.charAt(0)) + name.substring(1);

    String motor = options.getOrDefault("motor", "sparkmax").toLowerCase().replaceAll("\\s", "");
    if (!motor.equals("sparkmax") && !motor.equals("talonfx")) {
      SourceEdit.fail("motor must be sparkmax or talonfx, not \"" + motor + "\"");
    }
    String control = options.getOrDefault("control", "voltage").toLowerCase();
    if (!control.startsWith("voltage") && !control.contains("position")) {
      SourceEdit.fail("control must be voltage or position, not \"" + control + "\"");
    }

    new NewSubsystem(name, motor.equals("talonfx"), control.contains("position")).run();
  }

  private void run() {
    Path folder = SourceEdit.ROBOT_SOURCES.resolve("mechanisms").resolve(pkg);
    if (Files.exists(folder)) {
      SourceEdit.fail(folder + " already exists");
    }

    Map<String, String> files = new LinkedHashMap<>();
    files.put(name + "IO.java", io());
    files.put(name + ".java", mechanism());
    files.put(name + "IOSim.java", sim());
    files.put(
        name + (talon ? "IOTalonFX.java" : "IOSparkMax.java"), talon ? talonFx() : sparkMax());
    files.put(name + "Constants.java", constants());
    files.put(name + "Commands.java", fill(commandsFile()));
    files.forEach((file, content) -> SourceEdit.write(folder.resolve(file), content));
    System.out.println("Created " + folder + ":");
    files.keySet().forEach(file -> System.out.println("  " + file));

    SourceEdit wiring = wiring();
    if (wiring.ok()) {
      wiring.save();
      System.out.println(
          "\nWired " + name + " into Schematic, Robot, CommandFactory and the tests.");
    } else {
      System.out.println("\nThe new files are ready, but the wiring was NOT added, because:");
      wiring.problems().forEach(problem -> System.out.println("  " + problem));
      System.out.println("Add it by hand, using the indexer as the example to copy.");
    }
    System.out.println("\nNext:");
    System.out.println("  1. Set the CAN ID:  Robot: CAN IDs - change  (device " + constant + ")");
    System.out.println("  2. Check the motor settings in " + name + "Constants.java");
    System.out.println(
        "  3. Bind commands."
            + SourceEdit.lowerFirst(name)
            + ".run() to a button in TeleopBindings.java");
  }

  private String fill(String template) {
    return template
        .replace("{Name}", name)
        .replace("{name}", field)
        .replace("{NAME}", constant)
        .replace("{pkg}", pkg);
  }

  private String positionOnly(String template) {
    StringBuilder result = new StringBuilder();
    boolean inside = false;
    for (String line : template.split("\n", -1)) {
      if (line.strip().equals("//<position")) {
        inside = true;
      } else if (line.strip().equals("//position>")) {
        inside = false;
      } else if (!inside || position) {
        result.append(line).append('\n');
      }
    }
    return result.toString().stripTrailing() + "\n";
  }

  private String io() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import first.robot.mechanisms.framework.StateIO;
            import org.littletonrobotics.junction.AutoLog;

            public interface {Name}IO extends StateIO<{Name}IO.{Name}IOInputs, {Name}IO.{Name}Request> {
              @AutoLog
              public static class {Name}IOInputs {
                public boolean connected = false;
                public double position = 0.0;
                public double velocity = 0.0;
                public double appliedVolts = 0.0;
                public double currentAmps = 0.0;
              }

              public static enum {Name}Mode {
                //<position
                POSITION,
                //position>
                VOLTAGE,
                STOP
              }

              public record {Name}Request({Name}Mode mode, double targetPosition, double targetVolts) {
                public static final {Name}Request STOP = new {Name}Request({Name}Mode.STOP, 0.0, 0.0);

                public static {Name}Request volts(double volts) {
                  return new {Name}Request({Name}Mode.VOLTAGE, 0.0, volts);
                }
                //<position

                public static {Name}Request position(double position) {
                  return new {Name}Request({Name}Mode.POSITION, position, 0.0);
                }
                //position>
              }
            }
            """));
  }

  private String mechanism() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import first.robot.mechanisms.framework.StateMechanism;
            import first.robot.mechanisms.{pkg}.{Name}IO.{Name}Request;

            public class {Name} extends StateMechanism<{Name}IOInputsAutoLogged, {Name}Request> {
              public {Name}({Name}IO io) {
                super("{Name}", io, new {Name}IOInputsAutoLogged(), {Name}Request.STOP);
              }

              public void run() {
                write({Name}Request.volts({Name}Constants.RUN_VOLTS));
              }

              public void reverse() {
                write({Name}Request.volts(-{Name}Constants.RUN_VOLTS));
              }
              //<position

              public void setPosition(double position) {
                write({Name}Request.position(position));
              }
              //position>

              public void stop() {
                write({Name}Request.STOP);
              }

              public double getPosition() {
                return inputs.position;
              }
              //<position

              @Override
              public boolean atRequestedState() {
                return switch (requestedState().mode()) {
                  case POSITION ->
                      Math.abs(inputs.position - requestedState().targetPosition())
                          <= {Name}Constants.POSITION_TOLERANCE;
                  case VOLTAGE, STOP -> true;
                };
              }
              //position>
            }
            """));
  }

  private String sim() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            public class {Name}IOSim implements {Name}IO {
              private static final double DT = 0.02;
              private static final double MAX_SPEED = 10.0;

              private double position = 0.0;
              private double velocity = 0.0;
              private double appliedVolts = 0.0;

              @Override
              public void updateInputs({Name}IOInputs inputs) {
                inputs.connected = true;
                inputs.position = position;
                inputs.velocity = velocity;
                inputs.appliedVolts = appliedVolts;
                inputs.currentAmps = Math.abs(appliedVolts) * 2.0;
              }

              @Override
              public void applyOutputs({Name}Request request) {
                switch (request.mode()) {
                  //<position
                  case POSITION -> {
                    double error = request.targetPosition() - position;
                    velocity = Math.clamp(error / DT, -MAX_SPEED, MAX_SPEED);
                    appliedVolts = velocity / MAX_SPEED * 12.0;
                  }
                  //position>
                  case VOLTAGE -> {
                    appliedVolts = Math.clamp(request.targetVolts(), -12.0, 12.0);
                    velocity = appliedVolts / 12.0 * MAX_SPEED;
                  }
                  case STOP -> {
                    appliedVolts = 0.0;
                    velocity = 0.0;
                  }
                }
                position += velocity * DT;
              }
            }
            """));
  }

  private String sparkMax() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import static first.robot.mechanisms.{pkg}.{Name}Constants.*;

            import com.revrobotics.PersistMode;
            import com.revrobotics.RelativeEncoder;
            import com.revrobotics.ResetMode;
            //<position
            import com.revrobotics.spark.SparkClosedLoopController;
            import com.revrobotics.spark.SparkLowLevel;
            //position>
            import com.revrobotics.spark.SparkLowLevel.MotorType;
            import com.revrobotics.spark.SparkMax;
            import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
            import com.revrobotics.spark.config.SparkMaxConfig;
            import first.robot.Schematic;

            public class {Name}IOSparkMax implements {Name}IO {
              private final SparkMax motor;
              private final RelativeEncoder encoder;
              //<position
              private final SparkClosedLoopController controller;
              //position>

              public {Name}IOSparkMax() {
                motor = new SparkMax(Schematic.CAN_PORT, Schematic.{NAME}_CAN_ID, MotorType.kBrushless);

                var config = new SparkMaxConfig();
                config.inverted(MOTOR_INVERTED).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT);
                //<position
                config.closedLoop.pid(POSITION_KP, 0.0, POSITION_KD);
                //position>
                motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

                encoder = motor.getEncoder();
                //<position
                controller = motor.getClosedLoopController();
                //position>
              }

              @Override
              public void updateInputs({Name}IOInputs inputs) {
                var position = encoder.getPosition();
                var velocity = encoder.getVelocity();
                var appliedOutput = motor.getAppliedOutput();
                var busVoltage = motor.getBusVoltage();
                var current = motor.getOutputCurrent();
                inputs.connected =
                    position.isValid()
                        && velocity.isValid()
                        && appliedOutput.isValid()
                        && busVoltage.isValid()
                        && current.isValid();
                inputs.position = position.get();
                inputs.velocity = velocity.get() / 60.0;
                inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
                inputs.currentAmps = current.get();
              }

              @Override
              public void applyOutputs({Name}Request request) {
                switch (request.mode()) {
                  //<position
                  case POSITION ->
                      controller.setSetpoint(request.targetPosition(), SparkLowLevel.ControlType.kPosition);
                  //position>
                  case VOLTAGE -> motor.setVoltage(request.targetVolts());
                  case STOP -> motor.stopMotor();
                }
              }
            }
            """));
  }

  private String talonFx() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import static first.robot.mechanisms.{pkg}.{Name}Constants.*;

            import com.ctre.phoenix6.BaseStatusSignal;
            import com.ctre.phoenix6.StatusSignal;
            import com.ctre.phoenix6.configs.TalonFXConfiguration;
            //<position
            import com.ctre.phoenix6.controls.PositionVoltage;
            //position>
            import com.ctre.phoenix6.hardware.TalonFX;
            import com.ctre.phoenix6.signals.InvertedValue;
            import com.ctre.phoenix6.signals.NeutralModeValue;
            import first.robot.Schematic;
            import org.wpilib.units.measure.Angle;
            import org.wpilib.units.measure.AngularVelocity;
            import org.wpilib.units.measure.Current;
            import org.wpilib.units.measure.Voltage;

            public class {Name}IOTalonFX implements {Name}IO {
              private final TalonFX motor;
              //<position
              private final PositionVoltage positionControl = new PositionVoltage(0.0);
              //position>

              private final StatusSignal<Angle> position;
              private final StatusSignal<AngularVelocity> velocity;
              private final StatusSignal<Voltage> appliedVolts;
              private final StatusSignal<Current> statorCurrent;

              public {Name}IOTalonFX() {
                motor = new TalonFX(Schematic.{NAME}_CAN_ID, Schematic.CAN_BUS);

                var config = new TalonFXConfiguration();
                config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
                config.MotorOutput.Inverted =
                    MOTOR_INVERTED
                        ? InvertedValue.Clockwise_Positive
                        : InvertedValue.CounterClockwise_Positive;
                config.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT;
                config.CurrentLimits.StatorCurrentLimitEnable = true;
                //<position
                config.Slot0.kP = POSITION_KP;
                config.Slot0.kD = POSITION_KD;
                //position>
                motor.getConfigurator().apply(config);

                position = motor.getPosition();
                velocity = motor.getVelocity();
                appliedVolts = motor.getMotorVoltage();
                statorCurrent = motor.getStatorCurrent();

                BaseStatusSignal.setUpdateFrequencyForAll(
                    50.0, position, velocity, appliedVolts, statorCurrent);
                motor.optimizeBusUtilization();
              }

              @Override
              public void updateInputs({Name}IOInputs inputs) {
                inputs.connected =
                    BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent).isOK();
                inputs.position = position.getValueAsDouble();
                inputs.velocity = velocity.getValueAsDouble();
                inputs.appliedVolts = appliedVolts.getValueAsDouble();
                inputs.currentAmps = statorCurrent.getValueAsDouble();
              }

              @Override
              public void applyOutputs({Name}Request request) {
                switch (request.mode()) {
                  //<position
                  case POSITION -> motor.setControl(positionControl.withPosition(request.targetPosition()));
                  //position>
                  case VOLTAGE -> motor.setVoltage(request.targetVolts());
                  case STOP -> motor.stopMotor();
                }
              }
            }
            """));
  }

  private String constants() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import first.robot.util.tunable.Tunable;

            @Tunable
            public final class {Name}Constants {
              public static final boolean MOTOR_INVERTED = false;
              public static final int CURRENT_LIMIT = 30;

              public static double RUN_VOLTS = 6.0;
              //<position

              public static final double POSITION_KP = 0.1;
              public static final double POSITION_KD = 0.0;
              public static double POSITION_TOLERANCE = 0.5;
              //position>

              private {Name}Constants() {}
            }
            """));
  }

  private SourceEdit wiring() {
    SourceEdit edit = SourceEdit.begin();
    String mechanismClass = "first.robot.mechanisms." + pkg + "." + name;
    String hardwareIO = name + (talon ? "IOTalonFX" : "IOSparkMax");

    Path schematic = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
    edit.insertBefore(
        schematic,
        "\n  private static int forRobot(",
        fill("  public static final int {NAME}_CAN_ID = forRobot(0, 0, 0);\n"));

    Path robot = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");
    edit.addImport(robot, mechanismClass);
    edit.addImport(robot, mechanismClass + "IO");
    edit.addImport(robot, mechanismClass + "IOSim");
    edit.addImport(robot, "first.robot.mechanisms." + pkg + "." + hardwareIO);
    edit.insertBefore(
        robot,
        "  @NotLogged public final CommandGamepad driverController",
        fill("  @NotLogged public final {Name} {name};\n"));
    edit.replaceEach(
        robot,
        "^        vision =",
        3,
        fill("        {name} = new {Name}(new " + hardwareIO + "());\n        vision ="),
        fill("        {name} = new {Name}(new {Name}IOSim());\n        vision ="),
        fill("        {name} = new {Name}(new {Name}IO() {});\n        vision ="));
    edit.replaceEach(
        robot, "new CommandFactory\\(([^;]*?)\\);", 1, fill("new CommandFactory($1, {name});"));
    edit.insertBefore(
        robot,
        "\n    registerCommandOpModes();",
        fill("    {name}.setDefaultCommand(commands.{name}.idle());\n"));

    Path commands = SourceEdit.ROBOT_SOURCES.resolve("commands/CommandFactory.java");
    edit.addImport(commands, mechanismClass);
    edit.addImport(commands, mechanismClass + "Commands");
    edit.insertBefore(
        commands,
        "\n  private final Drive driveMechanism;",
        fill("  public final {Name}Commands {name};\n"));
    edit.replaceEach(
        commands,
        "public CommandFactory\\(([^)]*)\\) \\{",
        1,
        fill(
            "public CommandFactory($1, {Name} {name}) {\n"
                + "    this.{name} = new {Name}Commands({name});"));

    for (String test : new String[] {"RequestedStateTest.java", "DriveRequestTest.java"}) {
      Path file = SourceEdit.TEST_SOURCES.resolve(test);
      if (Files.exists(file)) {
        edit.addImport(file, mechanismClass);
        edit.addImport(file, mechanismClass + "IO");
        edit.replaceEach(
            file,
            "new CommandFactory\\(([^;]*?)\\);",
            1,
            fill("new CommandFactory($1, new {Name}(new {Name}IO() {}));"));
      }
    }
    return edit;
  }

  private static String commandsFile() {
    return """
        package first.robot.mechanisms.{pkg};

        import static first.robot.commands.CommandHelpers.hold;

        import org.wpilib.command3.Command;

        public class {Name}Commands {
          private final {Name} {name};

          public {Name}Commands({Name} {name}) {
            this.{name} = {name};
          }

          public Command idle() {
            return {name}
                .run(
                    coroutine -> {
                      {name}.stop();
                      coroutine.park();
                    })
                .withPriority(Command.LOWEST_PRIORITY)
                .named("{Name}.Idle");
          }

          public Command run() {
            return hold({name}, "{Name}.Run", {name}::run);
          }

          public Command reverse() {
            return hold({name}, "{Name}.Reverse", {name}::reverse);
          }
        }
        """;
  }
}
