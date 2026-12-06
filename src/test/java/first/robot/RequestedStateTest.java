package first.robot;

import static first.robot.commands.CommandHelpers.repeat;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Seconds;

import first.robot.commands.CommandFactory;
import first.robot.mechanisms.framework.Ownership;
import first.robot.mechanisms.framework.StateComponent;
import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.indexer.IndexerConstants;
import first.robot.mechanisms.indexer.IndexerIO;
import first.robot.mechanisms.indexer.IndexerIO.IndexerIOOutputMode;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.intake.IntakeConstants;
import first.robot.mechanisms.intake.extend.IntakeExtendIO;
import first.robot.mechanisms.intake.extend.IntakeExtendIO.ExtendIOOutputMode;
import first.robot.mechanisms.intake.extend.IntakeExtendIOSim;
import first.robot.mechanisms.intake.rollers.IntakeRollerIO;
import first.robot.mechanisms.intake.rollers.IntakeRollerIO.RollerIOOutputMode;
import first.robot.mechanisms.magiccarpet.MagicCarpet;
import first.robot.mechanisms.magiccarpet.MagicCarpetIO;
import first.robot.mechanisms.magiccarpet.MagicCarpetIO.MagicCarpetIOOutputMode;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.shooter.ShooterConstants;
import first.robot.mechanisms.shooter.ShooterIO;
import first.robot.mechanisms.shooter.ShooterIO.ShooterIOOutputMode;
import first.robot.mechanisms.shooter.ShooterIOSim;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.GyroIO;
import first.robot.mechanisms.swerve.ModuleIO;
import first.robot.util.tunable.TunableConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.units.Units;

class RequestedStateTest {
  private static class RecordingIndexerIO implements IndexerIO {
    IndexerIOOutputMode mode;
    double volts;

    @Override
    public void applyOutputs(IndexerIO.IndexerRequest request) {
      mode = request.mode();
      volts = request.targetVolts();
    }
  }

  private static class RecordingRollerIO implements IntakeRollerIO {
    RollerIOOutputMode mode;
    double volts;

    @Override
    public void applyOutputs(IntakeRollerIO.IntakeRollerRequest request) {
      mode = request.mode();
      volts = request.targetVolts();
    }
  }

  private static class RecordingExtendIO extends IntakeExtendIOSim {
    ExtendIOOutputMode mode;
    double position;
    double volts;
    boolean stuck;

    @Override
    public void applyOutputs(IntakeExtendIO.IntakeExtendRequest request) {
      mode = request.mode();
      position = request.targetPosition();
      volts = request.targetVolts();
      super.applyOutputs(stuck ? IntakeExtendIO.IntakeExtendRequest.STOP : request);
    }
  }

  private static class RecordingShooterIO extends ShooterIOSim {
    ShooterIOOutputMode mode;
    double volts;
    double velocityRadPerSec;

    @Override
    public void applyOutputs(ShooterIO.ShooterRequest request) {
      mode = request.mode();
      volts = request.targetVolts();
      velocityRadPerSec = request.targetVelocityRadPerSec();
      super.applyOutputs(request);
    }
  }

  private static class RecordingMagicCarpetIO implements MagicCarpetIO {
    MagicCarpetIOOutputMode mode;

    @Override
    public void applyOutputs(MagicCarpetIO.MagicCarpetRequest request) {
      mode = request.mode();
    }
  }

  private static final RecordingIndexerIO indexerIO = new RecordingIndexerIO();
  private static final RecordingRollerIO rollerIO = new RecordingRollerIO();
  private static final RecordingExtendIO extendIO = new RecordingExtendIO();
  private static final RecordingShooterIO shooterIO = new RecordingShooterIO();
  private static final RecordingMagicCarpetIO magicCarpetIO = new RecordingMagicCarpetIO();

  private static Scheduler scheduler;
  private static Indexer indexer;
  private static Intake intake;
  private static Shooter shooter;
  private static MagicCarpet magicCarpet;
  private static CommandFactory commands;

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    scheduler = Scheduler.getDefault();
    TunableConstants.register(IndexerConstants.class, IntakeConstants.class);

    Drive drive =
        new Drive(
            new GyroIO() {},
            new ModuleIO() {},
            new ModuleIO() {},
            new ModuleIO() {},
            new ModuleIO() {});
    indexer = new Indexer(indexerIO);
    intake = new Intake(extendIO, rollerIO);
    shooter = new Shooter(shooterIO);
    magicCarpet = new MagicCarpet(magicCarpetIO);
    commands = new CommandFactory(drive, magicCarpet, shooter, indexer, intake);

    shooter.setDefaultCommand(commands.shooter.idle());
    intake.setDefaultCommand(commands.intake.idle());
    indexer.setDefaultCommand(commands.indexer.idle());
    magicCarpet.setDefaultCommand(commands.magicCarpet.runWhile(() -> false));
  }

  @BeforeEach
  void reset() {
    setEnabled(true);
    scheduler.cancelAll();
    loop(2);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    assertEquals(enabled, RobotState.isEnabled());
  }

  private static void setFromDashboard(Class<?> constants, String field, double value) {
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    nt.getEntry(TunableConstants.keyFor(constants, field)).setDouble(value);
    nt.flushLocal();
  }

  private static void loop() {
    TunableConstants.pollForTesting();
    TunableConstants.update();
    scheduler.run();
    StateComponent.applyAllOutputs();
  }

  private static void loop(int times) {
    for (int i = 0; i < times; i++) {
      loop();
    }
  }

  @Test
  void requestIsExecutedInTheSameLoop() {
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);

    Command run = commands.indexer.run();
    scheduler.schedule(run);
    loop();
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(IndexerConstants.FEEDUP_VOLTS, indexerIO.volts);

    scheduler.cancel(run);
    loop();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode, "idle takes over after cancel");
  }

  @Test
  void mostRecentRequestWins() {
    scheduler.schedule(commands.indexer.run());
    loop();
    scheduler.schedule(commands.indexer.reverse());
    loop();
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(-IndexerConstants.FEEDUP_VOLTS, indexerIO.volts);

    indexer.feed();
    indexer.stop();
    indexer.applyOutputs();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);
  }

  @Test
  void shooterVelocityRequestReachesTheIO() {
    Command spinUp = commands.shooter.spinUp(1000);
    scheduler.schedule(spinUp);
    loop();
    assertEquals(ShooterIOOutputMode.VELOCITY, shooterIO.mode);
    assertEquals(Units.RPM.of(1000).in(Units.RadiansPerSecond), shooterIO.velocityRadPerSec, 1e-9);
    assertEquals(1000.0, shooter.getSetpoint().in(Units.RPM), 1e-6);

    for (int i = 0; i < 400 && !shooter.isAtSetpoint(); i++) {
      loop();
    }
    assertTrue(shooter.isAtSetpoint(), "sim flywheel should reach the setpoint on feedforward");

    scheduler.cancel(spinUp);
    loop();
    assertEquals(ShooterIOOutputMode.STOP, shooterIO.mode);
    assertEquals(0.0, shooter.getSetpoint().in(Units.RPM), 1e-9);
  }

  @Test
  void atRequestedStateFollowsTheMostRecentRequest() {
    assertTrue(shooter.atRequestedState(), "stopped has no target to reach");
    assertTrue(indexer.atRequestedState());
    assertTrue(magicCarpet.atRequestedState());

    Command spinUp = commands.shooter.spinUp(1000);
    scheduler.schedule(spinUp);
    scheduler.run();
    assertFalse(shooter.atRequestedState(), "not there in the loop the request was made");
    for (int i = 0; i < 400 && !shooter.atRequestedState(); i++) {
      loop();
    }
    assertTrue(shooter.atRequestedState());

    shooter.setTargetVelocity(Units.RPM.of(500));
    assertFalse(shooter.atRequestedState(), "a new target is not reached yet");
    shooter.setVoltage(3.0);
    assertTrue(shooter.atRequestedState(), "a voltage has no target to reach");
    scheduler.cancel(spinUp);

    intake.setExtendPosition(IntakeConstants.EXTEND_POS);
    assertFalse(intake.atRequestedState());
    intake.setExtendVolts(1.0);
    assertTrue(intake.atRequestedState());
  }

  @Test
  void shootWaitsForTheShooter() {
    Command shoot = commands.shoot();
    scheduler.schedule(shoot);
    loop(5);
    assertTrue(scheduler.isRunning(shoot), "keeps waiting while the shooter is stopped");
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);

    scheduler.schedule(commands.shooter.spinUp(1000));
    loop();
    assertEquals(
        IndexerIOOutputMode.STOP, indexerIO.mode, "no feeding before the shooter is ready");
    for (int i = 0; i < 400 && indexerIO.mode != IndexerIOOutputMode.VOLTAGE; i++) {
      assertFalse(shooter.isReadyToShoot());
      loop();
    }
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(IndexerConstants.FEEDUP_VOLTS, indexerIO.volts);
    assertTrue(shooter.isReadyToShoot());
  }

  @Test
  void slowCollapseGivesUpWhenTheArmNeverArrives() {
    scheduler.schedule(commands.intake.extendAndIntake());
    for (int i = 0; i < 2000 && !intake.isDeployed(); i++) {
      loop();
    }
    assertTrue(intake.isDeployed());

    extendIO.stuck = true;
    SimHooks.pauseTiming();
    try {
      Command bringIn = commands.intake.slowlyBringIn();
      scheduler.schedule(bringIn);
      int timeoutLoops = (int) (IntakeConstants.SLOW_COLLAPSE_TIMEOUT.in(Seconds) / 0.02);
      for (int i = 0; i < timeoutLoops - 10; i++) {
        loop();
        SimHooks.stepTiming(0.02);
      }
      assertEquals(ExtendIOOutputMode.VOLTAGE, extendIO.mode);
      assertEquals(IntakeConstants.SLOW_VOLTS, extendIO.volts);

      for (int i = 0; i < 20; i++) {
        loop();
        SimHooks.stepTiming(0.02);
      }
      assertEquals(ExtendIOOutputMode.STOP, extendIO.mode, "the voltage is taken off");
      assertTrue(scheduler.isRunning(bringIn));
    } finally {
      SimHooks.resumeTiming();
      extendIO.stuck = false;
    }
  }

  @Test
  void shakeSwingsBackWhenTheArmNeverArrives() {
    double collapseTimeout = IntakeConstants.SLOW_COLLAPSE_TIMEOUT.in(Seconds);
    setFromDashboard(IntakeConstants.class, "SLOW_COLLAPSE_TIMEOUT", 600);
    SimHooks.pauseTiming();
    try {
      scheduler.schedule(commands.intake.slowlyBringInThenShake());
      loop();
      assertEquals(ExtendIOOutputMode.VOLTAGE, extendIO.mode);
      for (int i = 0; i < 5000 && extendIO.mode != ExtendIOOutputMode.POSITION; i++) {
        loop();
        SimHooks.stepTiming(0.02);
      }
      assertEquals(ExtendIOOutputMode.POSITION, extendIO.mode, "collapsed and started shaking");
      double firstTarget = extendIO.position;

      double middle = firstTarget - IntakeConstants.SHAKE_POS_OFFSET;
      for (int i = 0; i < 200 && !intake.atPosition(middle, 0.1); i++) {
        loop();
        SimHooks.stepTiming(0.02);
      }
      assertTrue(intake.atPosition(middle, 0.1));
      extendIO.stuck = true;
      loop();
      assertEquals(firstTarget, extendIO.position, "still on the first swing");

      int swingLoops = (int) (IntakeConstants.SHAKE_SWING_TIMEOUT.in(Seconds) / 0.02);
      for (int i = 0; i < swingLoops; i++) {
        loop();
        SimHooks.stepTiming(0.02);
      }
      assertEquals(
          firstTarget - 2 * IntakeConstants.SHAKE_POS_OFFSET,
          extendIO.position,
          1e-9,
          "swung back after the timeout");
    } finally {
      SimHooks.resumeTiming();
      extendIO.stuck = false;
      setFromDashboard(IntakeConstants.class, "SLOW_COLLAPSE_TIMEOUT", collapseTimeout);
      loop();
    }
  }

  @Test
  void shooterFeedforwardVoltage() {
    double velocity = 100.0;
    assertEquals(
        ShooterConstants.FF_SCALAR * (ShooterConstants.KS + ShooterConstants.KV * velocity),
        ShooterIO.feedforwardVolts(velocity),
        1e-9);
    assertEquals(0.0, ShooterIO.feedforwardVolts(0.0));
    assertEquals(ShooterConstants.MAX_VOLTAGE, ShooterIO.feedforwardVolts(1e6));
  }

  @Test
  void rawShooterVoltageClearsTheSetpoint() {
    scheduler.schedule(commands.shooter.spinUp(1000));
    loop();
    scheduler.schedule(commands.shooter.setVoltage(() -> 2.0));
    loop();
    assertEquals(ShooterIOOutputMode.VOLTAGE, shooterIO.mode);
    assertEquals(2.0, shooterIO.volts);
    assertEquals(0.0, shooter.getSetpoint().in(Units.RPM), 1e-9);
    assertFalse(shooter.isReadyToShoot());
  }

  @Test
  void rawVoltageOnTheArmStopsWhenTheCommandEnds() {
    Command command = commands.intake.runExtendVolts(() -> 4);
    scheduler.schedule(command);
    loop();
    assertEquals(ExtendIOOutputMode.VOLTAGE, extendIO.mode);
    assertEquals(4.0, extendIO.volts);

    scheduler.cancel(command);
    loop();
    assertEquals(ExtendIOOutputMode.STOP, extendIO.mode);
  }

  @Test
  void disablingRequestsIdleStates() {
    scheduler.schedule(commands.indexer.run());
    scheduler.schedule(commands.intake.extendAndIntake());
    scheduler.schedule(commands.shooter.spinUp(1000));
    loop();
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(RollerIOOutputMode.VOLTAGE, rollerIO.mode);
    assertEquals(ShooterIOOutputMode.VELOCITY, shooterIO.mode);

    setEnabled(false);
    loop();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);
    assertEquals(RollerIOOutputMode.STOP, rollerIO.mode);
    assertEquals(ShooterIOOutputMode.STOP, shooterIO.mode);
    assertEquals(ExtendIOOutputMode.POSITION, extendIO.mode, "arm keeps its position target");

    setEnabled(true);
    loop();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode, "nothing resumes on re-enable");
    assertEquals(ShooterIOOutputMode.STOP, shooterIO.mode);
  }

  @Test
  void requestWithoutRequiringTheMechanismWarnsOnce() {
    int before = Ownership.warnings().size();
    scheduler.schedule(commands.indexer.run());
    loop(3);
    assertEquals(before, Ownership.warnings().size(), "the owner is not flagged");

    scheduler.cancelAll();
    scheduler.schedule(
        Command.noRequirements(coroutine -> repeat(coroutine, indexer::feed))
            .named("Test.Unowned"));
    loop(3);
    assertEquals(before + 1, Ownership.warnings().size(), "warned once, not every loop");
    assertTrue(Ownership.warnings().get(before).contains("Test.Unowned"));
    assertTrue(Ownership.warnings().get(before).contains("Indexer"));
  }

  @Test
  void magicCarpetFollowsItsCondition() {
    boolean[] shouldRun = {false};
    scheduler.schedule(commands.magicCarpet.runWhile(() -> shouldRun[0]));
    loop();
    assertEquals(MagicCarpetIOOutputMode.STOP, magicCarpetIO.mode);
    shouldRun[0] = true;
    loop();
    assertEquals(MagicCarpetIOOutputMode.DUTY_CYCLE, magicCarpetIO.mode);
  }

  @Test
  void dashboardChangeReachesARunningCommand() {
    double original = IndexerConstants.FEEDUP_VOLTS;
    scheduler.schedule(commands.indexer.run());
    loop();
    assertEquals(original, indexerIO.volts);

    setFromDashboard(IndexerConstants.class, "FEEDUP_VOLTS", 7.5);
    loop();
    assertEquals(7.5, IndexerConstants.FEEDUP_VOLTS);
    assertEquals(7.5, indexerIO.volts, "the running command picks up the new voltage");

    setFromDashboard(IndexerConstants.class, "FEEDUP_VOLTS", original);
    loop();
    assertEquals(original, indexerIO.volts);
  }

  @Test
  void dashboardChangeMovesTheIntakeTarget() {
    double original = IntakeConstants.EXTEND_POS;
    scheduler.schedule(commands.intake.extendAndIntake());
    loop();
    assertEquals(original, extendIO.position);

    setFromDashboard(IntakeConstants.class, "EXTEND_POS", -11.0);
    loop();
    assertEquals(-11.0, extendIO.position);

    setFromDashboard(IntakeConstants.class, "EXTEND_POS", original);
    loop();
    assertEquals(original, extendIO.position);
  }
}
