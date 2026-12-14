package first.robot;

import first.robot.commands.CommandFactory;
import first.robot.commands.auto.Autos;
import first.robot.commands.auto.PathEvents;
import first.robot.mechanisms.floor.Floor;
import first.robot.mechanisms.floor.FloorIO;
import first.robot.mechanisms.framework.StateComponent;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.intake.IntakeIO;
import first.robot.mechanisms.leds.LedRules;
import first.robot.mechanisms.leds.Leds;
import first.robot.mechanisms.rollers.Rollers;
import first.robot.mechanisms.rollers.RollersIO;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.shooter.ShooterIO;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.GyroIO;
import first.robot.mechanisms.swerve.ModuleIO;
import first.robot.mechanisms.tank.Tank;
import first.robot.mechanisms.tank.TankIO;
import first.robot.mechanisms.vision.Vision;
import first.robot.mechanisms.vision.VisionConstants;
import first.robot.mechanisms.vision.VisionIO;
import first.robot.opmodes.auto.CommandOpMode;
import first.robot.util.tunable.TunableConstants;
import java.io.File;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutputManager;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.RobotController;

@Logged
public class Robot extends OpModeRobot {
  @NotLogged public final Drive drive;
  @NotLogged public final Tank tank;
  @NotLogged public final Vision vision;
  @NotLogged public final Intake intake;
  @NotLogged public final Rollers rollers;
  @NotLogged public final Floor floor;
  @NotLogged public final Shooter shooter;
  @NotLogged public final CommandGamepad driverController = new CommandGamepad(0);
  @NotLogged public final CommandGamepad operatorController = new CommandGamepad(1);
  @NotLogged public final CommandFactory commands;
  @NotLogged public final Leds leds = new Leds();

  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    startLogger();

    TunableConstants.registerAll(Robot.class);

    switch (Constants.CURRENT_MODE) {
      case REAL -> {
        drive =
            Constants.TANK_DRIVE
                ? absentSwerve()
                : new Drive(
                    new GyroIO.Real(),
                    new ModuleIO.Real(0),
                    new ModuleIO.Real(1),
                    new ModuleIO.Real(2),
                    new ModuleIO.Real(3));
        tank = new Tank(Constants.TANK_DRIVE ? new TankIO.Real() : new TankIO() {});
        intake = new Intake(new IntakeIO.Real());
        rollers = new Rollers(new RollersIO.Real());
        floor = new Floor(new FloorIO.Real());
        shooter = new Shooter(new ShooterIO.Real());
        vision =
            new Vision(
                poseCorrections(),
                new VisionIO.Real(VisionConstants.CAMERA2_NAME, VisionConstants.ROBOT_TO_CAMERA2));
      }
      case SIM -> {
        drive =
            Constants.TANK_DRIVE
                ? absentSwerve()
                : new Drive(
                    new GyroIO() {},
                    new ModuleIO.Sim(),
                    new ModuleIO.Sim(),
                    new ModuleIO.Sim(),
                    new ModuleIO.Sim());
        tank = new Tank(Constants.TANK_DRIVE ? new TankIO.Sim() : new TankIO() {});
        intake = new Intake(new IntakeIO.Sim());
        rollers = new Rollers(new RollersIO.Sim());
        floor = new Floor(new FloorIO.Sim());
        shooter = new Shooter(new ShooterIO.Sim());
        vision =
            new Vision(
                poseCorrections(),
                new VisionIO.Sim(
                    VisionConstants.CAMERA2_NAME, VisionConstants.ROBOT_TO_CAMERA2, this::pose));
      }
      default -> {
        drive = absentSwerve();
        tank = new Tank(new TankIO() {});
        intake = new Intake(new IntakeIO() {});
        rollers = new Rollers(new RollersIO() {});
        floor = new Floor(new FloorIO() {});
        shooter = new Shooter(new ShooterIO() {});
        vision = new Vision(poseCorrections(), new VisionIO() {});
      }
    }

    commands = new CommandFactory(drive, tank, intake, rollers, floor, shooter);
    PathEvents.bind(commands);
    LedRules.add(leds, this);

    drive.setDefaultCommand(commands.drive.idle());
    tank.setDefaultCommand(commands.tank.idle());
    intake.setDefaultCommand(commands.intake.idle());
    rollers.setDefaultCommand(commands.rollers.idle());
    floor.setDefaultCommand(commands.floor.idle());
    shooter.setDefaultCommand(commands.shooter.idle());

    registerCommandOpModes();

    AutoLogOutputManager.addObject(this);
  }

  private static Drive absentSwerve() {
    return new Drive(
        new GyroIO() {},
        new ModuleIO() {},
        new ModuleIO() {},
        new ModuleIO() {},
        new ModuleIO() {});
  }

  private Vision.VisionConsumer poseCorrections() {
    return Constants.TANK_DRIVE ? tank::addVisionMeasurement : drive::addVisionMeasurement;
  }

  public Pose2d pose() {
    return Constants.TANK_DRIVE ? tank.getPose() : drive.getPose();
  }

  private void registerCommandOpModes() {
    Autos autos = new Autos(drive, commands);

    String characterization = "Characterization";
    addCommandOpMode(
        "Drive Wheel Radius Characterization",
        characterization,
        commands.drive::wheelRadiusCharacterization);
    addCommandOpMode(
        "Drive Simple FF Characterization",
        characterization,
        commands.drive::feedforwardCharacterization);
    publishOpModes();
  }

  private void addCommandOpMode(String name, String group, Supplier<Command> command) {
    addOpMode(RobotMode.AUTONOMOUS, name, group, () -> new CommandOpMode(command));
  }

  private static void startLogger() {
    Logger.recordMetadata("ProjectName", "2027-wpilib");

    switch (Constants.CURRENT_MODE) {
      case REAL -> {
        Logger.addDataReceiver(new WPILOGWriter(realLogDirectory()));
        Logger.addDataReceiver(new NT4Publisher());
      }
      case SIM -> Logger.addDataReceiver(new NT4Publisher());
      case REPLAY -> {
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
      }
    }

    Logger.AdvancedHooks.disableRobotBaseCheck();
    Logger.start();
  }

  private static String realLogDirectory() {
    File usb = new File("/u");
    if (usb.isDirectory() && usb.canWrite()) {
      return "/u/logs";
    }
    return "/home/systemcore/logs";
  }

  @Override
  public void robotPeriodic() {
    long periodicBeforeStart = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicBeforeUser();
    long userCodeStart = RobotController.getMonotonicTime();

    TunableConstants.update();

    scheduler.run();

    drive.applyOutputs();
    StateComponent.applyAllOutputs();
    leds.periodic();

    Epilogue.update(this);

    long userCodeEnd = RobotController.getMonotonicTime();
    Logger.AdvancedHooks.invokePeriodicAfterUser(
        userCodeEnd - userCodeStart, userCodeStart - periodicBeforeStart);
  }
}
