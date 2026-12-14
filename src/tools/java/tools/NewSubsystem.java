package tools;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.stream.Collectors;

public final class NewSubsystem {
  private final String name;
  private final String field;
  private final String constant;
  private final String pkg;
  private final boolean talon;
  private final boolean position;
  private final boolean velocity;
  private final String feedforward;
  private final int motors;
  private final String gearRatio;
  private final String slewRate;

  private NewSubsystem(
      String name,
      boolean talon,
      String control,
      String feedforward,
      int motors,
      String gearRatio,
      String slewRate) {
    this.name = name;
    this.field = SourceEdit.lowerFirst(name);
    this.constant = SourceEdit.upperSnake(name);
    this.pkg = name.toLowerCase();
    this.talon = talon;
    this.position = control.equals("position");
    this.velocity = control.equals("velocity");
    this.feedforward = feedforward;
    this.motors = motors;
    this.gearRatio = gearRatio;
    this.slewRate = slewRate;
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
    String control = options.getOrDefault("control", "voltage").toLowerCase().strip();
    if (!control.matches("voltage|position|velocity")) {
      SourceEdit.fail("control must be voltage, position or velocity, not \"" + control + "\"");
    }
    String feedforward = options.getOrDefault("feedforward", "none").toLowerCase().strip();
    if (!feedforward.matches("none|simple|elevator")) {
      SourceEdit.fail("feedforward must be none, simple or elevator, not \"" + feedforward + "\"");
    }
    if (!feedforward.equals("none") && control.equals("voltage")) {
      SourceEdit.fail("feedforward needs control=position or control=velocity");
    }
    if (feedforward.equals("elevator") && !control.equals("position")) {
      SourceEdit.fail(
          "feedforward=elevator holds a height against gravity, so it needs control=position");
    }

    String count = options.getOrDefault("motors", "1").strip();
    if (!count.matches("[1-4]")) {
      SourceEdit.fail("motors must be a number from 1 to 4, not \"" + count + "\"");
    }

    String gearRatio = options.getOrDefault("gearRatio", "1").strip();
    if (!gearRatio.matches("\\d{1,4}(\\.\\d{1,6})?") || Double.parseDouble(gearRatio) <= 0.0) {
      SourceEdit.fail(
          "gearRatio is motor turns per one turn of the mechanism, for example 12.5; not \""
              + gearRatio
              + "\"");
    }
    if (!gearRatio.contains(".")) {
      gearRatio += ".0";
    }

    String slewRate = options.getOrDefault("slewRate", "0").strip();
    if (!slewRate.matches("\\d{1,4}(\\.\\d{1,6})?")) {
      SourceEdit.fail(
          "slewRate is how many volts per second a voltage request may change by, for example 24;"
              + " 0 leaves it out; not \""
              + slewRate
              + "\"");
    }
    if (!slewRate.contains(".")) {
      slewRate += ".0";
    }

    new NewSubsystem(
            name,
            motor.equals("talonfx"),
            control,
            feedforward,
            Integer.parseInt(count),
            gearRatio,
            slewRate)
        .run();
  }

  private void run() {
    Path folder = SourceEdit.ROBOT_SOURCES.resolve("mechanisms").resolve(pkg);
    if (Files.exists(folder)) {
      SourceEdit.fail(folder + " already exists");
    }

    Map<String, String> files = new LinkedHashMap<>();
    files.put(name + ".java", mechanism());
    files.put(name + "IO.java", io());
    files.put(name + "Constants.java", constants());
    files.forEach((file, content) -> SourceEdit.write(folder.resolve(file), content));
    System.out.println("Created " + folder + ":");
    files.keySet().forEach(file -> System.out.println("  " + file));

    SourceEdit wiring = wiring();
    if (wiring.ok()) {
      wiring.save();
      System.out.println("\nWired " + name + " into Schematic, Robot and CommandFactory.");
    } else {
      System.out.println("\nThe new files are ready, but the wiring was NOT added, because:");
      wiring.problems().forEach(problem -> System.out.println("  " + problem));
      System.out.println(
          "Add it by hand: a field and constructor line in Robot, and a field in CommandFactory.");
    }
    System.out.println("\nNext:");
    System.out.println(
        "  1. Set the CAN ID"
            + (motors > 1 ? "s" : "")
            + ":  Robot: CAN IDs - change  (device "
            + String.join(", ", devices())
            + ")");
    System.out.println("  2. Check the motor settings in " + name + "Constants.java");
    System.out.println(
        "  3. Bind commands."
            + SourceEdit.lowerFirst(name)
            + ".run() to a button in TeleopBindings.java");
  }

  private List<String> devices() {
    List<String> devices = new ArrayList<>();
    if (motors == 1) {
      devices.add(constant);
    } else {
      for (int n = 1; n <= motors; n++) {
        devices.add(constant + "_" + n);
      }
    }
    return devices;
  }

  private String eachMotor(String template) {
    StringBuilder result = new StringBuilder();
    StringBuilder block = null;
    boolean skipping = false;
    for (String line : template.split("\n", -1)) {
      String marker = line.strip();
      if (marker.equals("//<each")) {
        block = new StringBuilder();
      } else if (marker.equals("//each>")) {
        for (int n = 2; n <= motors; n++) {
          result.append(block.toString().replace("{n}", Integer.toString(n)));
        }
        block = null;
      } else if (marker.equals("//<several")) {
        skipping = motors == 1;
      } else if (marker.equals("//several>")) {
        skipping = false;
      } else if (block != null) {
        block.append(line).append('\n');
      } else if (!skipping) {
        result.append(line).append('\n');
      }
    }
    return result.toString().stripTrailing() + "\n";
  }

  private static String nest(
      String outer,
      String inner,
      String oldHeader,
      String newHeader,
      String oldName,
      String newName) {
    int classStart = inner.indexOf(oldHeader);
    String imports =
        inner
            .substring(0, classStart)
            .lines()
            .filter(line -> line.startsWith("import ") || line.strip().startsWith("//"))
            .collect(Collectors.joining("\n"));
    String body =
        inner.substring(classStart).replace(oldHeader, newHeader).replace(oldName, newName).strip();
    int firstImport = outer.indexOf("import ");
    int firstMarker = outer.indexOf("//<");
    if (firstMarker >= 0 && firstMarker < firstImport) {
      firstImport = firstMarker;
    }
    int lastBrace = outer.lastIndexOf('}');
    return outer.substring(0, firstImport)
        + imports
        + "\n"
        + outer.substring(firstImport, lastBrace).stripTrailing()
        + "\n\n"
        + body.indent(2)
        + "}\n";
  }

  private String fill(String template) {
    return (template.contains("//<") ? eachMotor(template) : template)
        .replace("{INVERTED}", motors == 1 ? "MOTOR_INVERTED" : "MOTOR_1_INVERTED")
        .replace("{ID}", devices().get(0) + "_CAN_ID")
        .replace("{Name}", name)
        .replace("{name}", field)
        .replace("{NAME}", constant)
        .replace("{TARGET}", velocity ? "targetVelocity" : "targetPosition")
        .replace("{SIM_MAX_SPEED}", velocity ? "100.0" : "10.0")
        .replace("{GEAR}", gearRatio)
        .replace("{SLEW}", slewRate)
        .replace("{VOLTS}", slew() ? "volts" : "request.targetVolts()")
        .replace("{pkg}", pkg);
  }

  private static final List<String> FLAGS =
      List.of("position", "velocity", "ff", "kv", "elevator", "slew");

  private boolean slew() {
    return Double.parseDouble(slewRate) > 0.0;
  }

  private boolean enabled(String flag) {
    return switch (flag) {
      case "position" -> position;
      case "velocity" -> velocity;
      case "ff" -> !feedforward.equals("none");
      case "kv" -> velocity && !feedforward.equals("none");
      case "elevator" -> feedforward.equals("elevator");
      case "slew" -> slew();
      default -> true;
    };
  }

  private String positionOnly(String template) {
    StringBuilder result = new StringBuilder();
    boolean keep = true;
    for (String line : template.split("\n", -1)) {
      String marker = line.strip();
      if (marker.startsWith("//<") && FLAGS.contains(marker.substring(3))) {
        keep = enabled(marker.substring(3));
      } else if (marker.startsWith("//")
          && marker.endsWith(">")
          && FLAGS.contains(marker.substring(2, marker.length() - 1))) {
        keep = true;
      } else if (keep) {
        result.append(line).append('\n');
      }
    }
    return result.toString().stripTrailing() + "\n";
  }

  private String io() {
    String merged =
        nest(
            nest(
                ioInterface(),
                sim(),
                "public class {Name}IOSim",
                "class Sim",
                "{Name}IOSim",
                "Sim"),
            talon ? talonFx() : sparkMax(),
            "public class " + hardwareClass(),
            "class Real",
            hardwareClass(),
            "Real");
    return fill(positionOnly(merged));
  }

  private String hardwareClass() {
    return talon ? "{Name}IOTalonFX" : "{Name}IOSparkMax";
  }

  private String ioInterface() {
    return """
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
                //<velocity
                VELOCITY,
                //velocity>
                VOLTAGE,
                STOP
              }

              public record {Name}Request({Name}Mode mode, double {TARGET}, double targetVolts) {
                public static final {Name}Request STOP = new {Name}Request({Name}Mode.STOP, 0.0, 0.0);

                public static {Name}Request volts(double volts) {
                  return new {Name}Request({Name}Mode.VOLTAGE, 0.0, volts);
                }
                //<position

                public static {Name}Request position(double position) {
                  return new {Name}Request({Name}Mode.POSITION, position, 0.0);
                }
                //position>
                //<velocity

                public static {Name}Request velocity(double velocity) {
                  return new {Name}Request({Name}Mode.VELOCITY, velocity, 0.0);
                }
                //velocity>
              }
            }
            """;
  }

  private String mechanism() {
    return fill(
        positionOnly(
            nest(
                mechanismClass(),
                commandsFile(),
                "public class {Name}Commands",
                "public static class Commands",
                "{Name}Commands",
                "Commands")));
  }

  private String mechanismClass() {
    return """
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
              //<velocity

              public void setVelocity(double velocity) {
                write({Name}Request.velocity(velocity));
              }

              public void spin() {
                setVelocity({Name}Constants.TARGET_VELOCITY);
              }
              //velocity>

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
              //<velocity

              public double getVelocity() {
                return inputs.velocity;
              }

              @Override
              public boolean atRequestedState() {
                return switch (requestedState().mode()) {
                  case VELOCITY ->
                      Math.abs(inputs.velocity - requestedState().targetVelocity())
                          <= {Name}Constants.VELOCITY_TOLERANCE;
                  case VOLTAGE, STOP -> true;
                };
              }
              //velocity>
            }
            """;
  }

  private String sim() {
    return """
            package first.robot.mechanisms.{pkg};

            //<slew
            import org.wpilib.math.filter.SlewRateLimiter;
            //slew>

            public class {Name}IOSim implements {Name}IO {
              //<slew
              private final SlewRateLimiter voltsLimiter = new SlewRateLimiter(VOLTAGE_SLEW_RATE);
              //slew>
              private static final double DT = 0.02;
              private static final double MAX_SPEED = {SIM_MAX_SPEED};
              //<velocity
              private static final double MAX_ACCELERATION = 200.0;
              //velocity>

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
                //<slew
                double volts = rampedVolts(request);
                //slew>
                switch (request.mode()) {
                  //<position
                  case POSITION -> {
                    double error = request.targetPosition() - position;
                    velocity = Math.clamp(error / DT, -MAX_SPEED, MAX_SPEED);
                    appliedVolts = velocity / MAX_SPEED * 12.0;
                  }
                  //position>
                  //<velocity
                  case VELOCITY -> {
                    double target = Math.clamp(request.targetVelocity(), -MAX_SPEED, MAX_SPEED);
                    double step = MAX_ACCELERATION * DT;
                    velocity += Math.clamp(target - velocity, -step, step);
                    appliedVolts = velocity / MAX_SPEED * 12.0;
                  }
                  //velocity>
                  case VOLTAGE -> {
                    appliedVolts = Math.clamp({VOLTS}, -12.0, 12.0);
                    velocity = appliedVolts / 12.0 * MAX_SPEED;
                  }
                  case STOP -> {
                    appliedVolts = 0.0;
                    velocity = 0.0;
                  }
                }
                position += velocity * DT;
              }

              //<slew
              private double rampedVolts({Name}Request request) {
                if (request.mode() != {Name}Mode.VOLTAGE) {
                  voltsLimiter.reset(0.0);
                  return 0.0;
                }
                return voltsLimiter.calculate(request.targetVolts());
              }
              //slew>
            }
            """;
  }

  private String sparkMax() {
    return """
            package first.robot.mechanisms.{pkg};

            import static first.robot.mechanisms.{pkg}.{Name}Constants.*;

            import com.revrobotics.PersistMode;
            import com.revrobotics.RelativeEncoder;
            import com.revrobotics.ResetMode;
            //<position
            import com.revrobotics.spark.SparkClosedLoopController;
            import com.revrobotics.spark.SparkLowLevel;
            //position>
            //<velocity
            import com.revrobotics.spark.SparkClosedLoopController;
            import com.revrobotics.spark.SparkLowLevel;
            //velocity>
            import com.revrobotics.spark.SparkLowLevel.MotorType;
            import com.revrobotics.spark.SparkMax;
            import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
            import com.revrobotics.spark.config.SparkMaxConfig;
            import first.robot.Schematic;
            //<slew
            import org.wpilib.math.filter.SlewRateLimiter;
            //slew>

            public class {Name}IOSparkMax implements {Name}IO {
              //<slew
              private final SlewRateLimiter voltsLimiter = new SlewRateLimiter(VOLTAGE_SLEW_RATE);
              //slew>
              private final SparkMax motor;
              //<each
              private final SparkMax motor{n};
              //each>
              private final RelativeEncoder encoder;
              //<position
              private final SparkClosedLoopController controller;
              //position>
              //<velocity
              private final SparkClosedLoopController controller;
              //velocity>

              public {Name}IOSparkMax() {
                motor = new SparkMax(Schematic.CAN_PORT, Schematic.{ID}, MotorType.kBrushless);

                var config = new SparkMaxConfig();
                config.inverted({INVERTED}).idleMode(IdleMode.kBrake).smartCurrentLimit(CURRENT_LIMIT);
                //<position
                config.closedLoop.pid(POSITION_KP, 0.0, POSITION_KD);
                //position>
                //<velocity
                config.closedLoop.pid(VELOCITY_KP / 60.0, 0.0, VELOCITY_KD / 60.0);
                //velocity>
                //<ff
                config.closedLoop.feedForward.kS(FEEDFORWARD_KS);
                //ff>
                //<kv
                config.closedLoop.feedForward.kV(FEEDFORWARD_KV / 60.0);
                //kv>
                //<elevator
                config.closedLoop.feedForward.kG(FEEDFORWARD_KG);
                //elevator>
                motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
                //<each

                motor{n} =
                    new SparkMax(Schematic.CAN_PORT, Schematic.{NAME}_{n}_CAN_ID, MotorType.kBrushless);
                var config{n} = new SparkMaxConfig();
                config{n}
                    .idleMode(IdleMode.kBrake)
                    .smartCurrentLimit(CURRENT_LIMIT)
                    .follow(motor, MOTOR_{n}_OPPOSES_MOTOR_1);
                motor{n}.configure(
                    config{n}, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
                //each>

                encoder = motor.getEncoder();
                //<position
                controller = motor.getClosedLoopController();
                //position>
                //<velocity
                controller = motor.getClosedLoopController();
                //velocity>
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
                inputs.position = position.get() / GEAR_RATIO;
                inputs.velocity = velocity.get() / 60.0 / GEAR_RATIO;
                inputs.appliedVolts = appliedOutput.get() * busVoltage.get();
                inputs.currentAmps = current.get();
                //<each

                var current{n} = motor{n}.getOutputCurrent();
                inputs.connected &= current{n}.isValid();
                inputs.currentAmps += current{n}.get();
                //each>
              }

              @Override
              public void applyOutputs({Name}Request request) {
                //<slew
                double volts = rampedVolts(request);
                //slew>
                switch (request.mode()) {
                  //<position
                  case POSITION ->
                      controller.setSetpoint(
                request.targetPosition() * GEAR_RATIO, SparkLowLevel.ControlType.kPosition);
                  //position>
                  //<velocity
                  case VELOCITY ->
                      controller.setSetpoint(
                          request.targetVelocity() * GEAR_RATIO * 60.0, SparkLowLevel.ControlType.kVelocity);
                  //velocity>
                  case VOLTAGE -> motor.setVoltage({VOLTS});
                  case STOP -> motor.stopMotor();
                }
              }

              //<slew
              private double rampedVolts({Name}Request request) {
                if (request.mode() != {Name}Mode.VOLTAGE) {
                  voltsLimiter.reset(0.0);
                  return 0.0;
                }
                return voltsLimiter.calculate(request.targetVolts());
              }
              //slew>
            }
            """;
  }

  private String talonFx() {
    return """
            package first.robot.mechanisms.{pkg};

            import static first.robot.mechanisms.{pkg}.{Name}Constants.*;

            import com.ctre.phoenix6.BaseStatusSignal;
            import com.ctre.phoenix6.StatusSignal;
            import com.ctre.phoenix6.configs.TalonFXConfiguration;
            //<several
            import com.ctre.phoenix6.controls.Follower;
            //several>
            //<position
            import com.ctre.phoenix6.controls.PositionVoltage;
            //position>
            //<velocity
            import com.ctre.phoenix6.controls.VelocityVoltage;
            //velocity>
            import com.ctre.phoenix6.hardware.TalonFX;
            //<elevator
            import com.ctre.phoenix6.signals.GravityTypeValue;
            //elevator>
            import com.ctre.phoenix6.signals.InvertedValue;
            //<several
            import com.ctre.phoenix6.signals.MotorAlignmentValue;
            //several>
            import com.ctre.phoenix6.signals.NeutralModeValue;
            import first.robot.Schematic;
            //<slew
            import org.wpilib.math.filter.SlewRateLimiter;
            //slew>
            import org.wpilib.units.measure.Angle;
            import org.wpilib.units.measure.AngularVelocity;
            import org.wpilib.units.measure.Current;
            import org.wpilib.units.measure.Voltage;

            public class {Name}IOTalonFX implements {Name}IO {
              //<slew
              private final SlewRateLimiter voltsLimiter = new SlewRateLimiter(VOLTAGE_SLEW_RATE);
              //slew>
              private final TalonFX motor;
              //<each
              private final TalonFX motor{n};
              private final Follower follow{n} =
                  new Follower(
                      Schematic.{ID},
                      MOTOR_{n}_OPPOSES_MOTOR_1 ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned);
              //each>
              //<position
              private final PositionVoltage positionControl = new PositionVoltage(0.0);
              //position>
              //<velocity
              private final VelocityVoltage velocityControl = new VelocityVoltage(0.0);
              //velocity>

              private final StatusSignal<Angle> position;
              private final StatusSignal<AngularVelocity> velocity;
              private final StatusSignal<Voltage> appliedVolts;
              private final StatusSignal<Current> statorCurrent;
              //<each
              private final StatusSignal<Current> statorCurrent{n};
              //each>

              public {Name}IOTalonFX() {
                motor = new TalonFX(Schematic.{ID}, Schematic.CAN_BUS);

                var config = new TalonFXConfiguration();
                config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
                config.MotorOutput.Inverted =
                    {INVERTED}
                        ? InvertedValue.Clockwise_Positive
                        : InvertedValue.CounterClockwise_Positive;
                config.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT;
                config.CurrentLimits.StatorCurrentLimitEnable = true;
                //<position
                config.Slot0.kP = POSITION_KP;
                config.Slot0.kD = POSITION_KD;
                //position>
                //<velocity
                config.Slot0.kP = VELOCITY_KP;
                config.Slot0.kD = VELOCITY_KD;
                //velocity>
                //<ff
                config.Slot0.kS = FEEDFORWARD_KS;
                //ff>
                //<kv
                config.Slot0.kV = FEEDFORWARD_KV;
                //kv>
                //<elevator
                config.Slot0.kG = FEEDFORWARD_KG;
                config.Slot0.GravityType = GravityTypeValue.Elevator_Static;
                //elevator>
                motor.getConfigurator().apply(config);

                position = motor.getPosition();
                velocity = motor.getVelocity();
                appliedVolts = motor.getMotorVoltage();
                statorCurrent = motor.getStatorCurrent();

                BaseStatusSignal.setUpdateFrequencyForAll(
                    50.0, position, velocity, appliedVolts, statorCurrent);
                //<several
                BaseStatusSignal.setUpdateFrequencyForAll(
                    50.0, motor.getDutyCycle(), motor.getTorqueCurrent());
                //several>
                motor.optimizeBusUtilization();
                //<each

                motor{n} = new TalonFX(Schematic.{NAME}_{n}_CAN_ID, Schematic.CAN_BUS);
                var config{n} = new TalonFXConfiguration();
                config{n}.MotorOutput.NeutralMode = NeutralModeValue.Brake;
                config{n}.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT;
                config{n}.CurrentLimits.StatorCurrentLimitEnable = true;
                motor{n}.getConfigurator().apply(config{n});
                statorCurrent{n} = motor{n}.getStatorCurrent();
                BaseStatusSignal.setUpdateFrequencyForAll(50.0, statorCurrent{n});
                motor{n}.optimizeBusUtilization();
                //each>
              }

              @Override
              public void updateInputs({Name}IOInputs inputs) {
                inputs.connected =
                    BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent).isOK();
                inputs.position = position.getValueAsDouble() / GEAR_RATIO;
                inputs.velocity = velocity.getValueAsDouble() / GEAR_RATIO;
                inputs.appliedVolts = appliedVolts.getValueAsDouble();
                inputs.currentAmps = statorCurrent.getValueAsDouble();
                //<each

                inputs.connected &= BaseStatusSignal.refreshAll(statorCurrent{n}).isOK();
                inputs.currentAmps += statorCurrent{n}.getValueAsDouble();
                //each>
              }

              @Override
              public void applyOutputs({Name}Request request) {
                //<slew
                double volts = rampedVolts(request);
                //slew>
                switch (request.mode()) {
                  //<position
                  case POSITION -> motor.setControl(positionControl.withPosition(request.targetPosition() * GEAR_RATIO));
                  //position>
                  //<velocity
                  case VELOCITY -> motor.setControl(velocityControl.withVelocity(request.targetVelocity() * GEAR_RATIO));
                  //velocity>
                  case VOLTAGE -> motor.setVoltage({VOLTS});
                  case STOP -> motor.stopMotor();
                }
                //<each
                motor{n}.setControl(follow{n});
                //each>
              }

              //<slew
              private double rampedVolts({Name}Request request) {
                if (request.mode() != {Name}Mode.VOLTAGE) {
                  voltsLimiter.reset(0.0);
                  return 0.0;
                }
                return voltsLimiter.calculate(request.targetVolts());
              }
              //slew>
            }
            """;
  }

  private String constants() {
    return fill(
        positionOnly(
            """
            package first.robot.mechanisms.{pkg};

            import first.robot.util.tunable.Tunable;

            @Tunable
            public final class {Name}Constants {
              public static final boolean {INVERTED} = false;
              //<each
              public static final boolean MOTOR_{n}_OPPOSES_MOTOR_1 = false;
              //each>
              public static final int CURRENT_LIMIT = 30;
              public static final double GEAR_RATIO = {GEAR};

              public static double RUN_VOLTS = 6.0;
              //<slew
              public static final double VOLTAGE_SLEW_RATE = {SLEW};
              //slew>
              //<position

              public static final double POSITION_KP = 0.1;
              public static final double POSITION_KD = 0.0;
              public static double POSITION_TOLERANCE = 0.5;
              //position>
              //<velocity

              public static final double VELOCITY_KP = 0.01;
              public static final double VELOCITY_KD = 0.0;
              public static double TARGET_VELOCITY = 50.0;
              public static double VELOCITY_TOLERANCE = 2.0;
              //velocity>
              //<ff

              public static final double FEEDFORWARD_KS = 0.0;
              //ff>
              //<kv
              public static final double FEEDFORWARD_KV = 0.12;
              //kv>
              //<elevator
              public static final double FEEDFORWARD_KG = 0.0;
              //elevator>

              private {Name}Constants() {}
            }
            """));
  }

  private SourceEdit wiring() {
    SourceEdit edit = SourceEdit.begin();
    String mechanismClass = "first.robot.mechanisms." + pkg + "." + name;

    Path schematic = SourceEdit.ROBOT_SOURCES.resolve("Schematic.java");
    StringBuilder canIds = new StringBuilder();
    for (String device : devices()) {
      canIds.append("  public static final int " + device + "_CAN_ID = forRobot(0, 0, 0);\n");
    }
    edit.insertBefore(schematic, "\n  private static int forRobot(", canIds.toString());

    Path robot = SourceEdit.ROBOT_SOURCES.resolve("Robot.java");
    edit.addImport(robot, mechanismClass);
    edit.addImport(robot, mechanismClass + "IO");
    edit.insertBefore(
        robot,
        "  @NotLogged public final CommandGamepad driverController",
        fill("  @NotLogged public final {Name} {name};\n"));
    edit.replaceEach(
        robot,
        "^        vision =",
        3,
        fill("        {name} = new {Name}(new {Name}IO.Real());\n        vision ="),
        fill("        {name} = new {Name}(new {Name}IO.Sim());\n        vision ="),
        fill("        {name} = new {Name}(new {Name}IO() {});\n        vision ="));
    edit.replaceEach(
        robot, "new CommandFactory\\(([^;]*?)\\);", 1, fill("new CommandFactory($1, {name});"));
    edit.insertBefore(
        robot,
        "\n    registerCommandOpModes();",
        fill("    {name}.setDefaultCommand(commands.{name}.idle());\n"));

    Path commands = SourceEdit.ROBOT_SOURCES.resolve("commands/CommandFactory.java");
    edit.addImport(commands, mechanismClass);
    edit.insertBefore(
        commands, "\n  public CommandFactory(", fill("  public final {Name}.Commands {name};\n"));
    edit.replaceEach(
        commands,
        "public CommandFactory\\(([^)]*)\\) \\{",
        1,
        fill(
            "public CommandFactory($1, {Name} {name}) {\n"
                + "    this.{name} = new {Name}.Commands({name});"));

    return edit;
  }

  private static String commandsFile() {
    return """
        package first.robot.mechanisms.{pkg};

        import first.robot.commands.CommandHelpers;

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
            return CommandHelpers.run({name}, "{Name}.Run", {name}::run);
          }

          public Command reverse() {
            return CommandHelpers.run({name}, "{Name}.Reverse", {name}::reverse);
          }

          //<velocity
          public Command spin() {
            return CommandHelpers.run({name}, "{Name}.Spin", {name}::spin);
          }

          //velocity>
          public Command untilAtRequestedState() {
            return {name}.untilAtRequestedState();
          }

          public Command whenReady(Command hold, Command next) {
            return {name}.whenReady(hold, next);
          }
        }
        """;
  }
}
