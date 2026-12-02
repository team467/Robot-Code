package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.constants.IntakeConstants;
import first.robot.mechanisms.Intake.Extend.IntakeExtendIO;
import first.robot.mechanisms.Intake.Extend.IntakeExtendIO.ExtendIOOutputMode;
import first.robot.mechanisms.Intake.Extend.IntakeExtendIOSim;
import first.robot.mechanisms.Intake.Intake;
import first.robot.mechanisms.Intake.Rollers.IntakeRollerIO;
import first.robot.mechanisms.Intake.Rollers.IntakeRollerIO.RollerIOOutputMode;
import first.robot.mechanisms.indexer.Indexer;
import first.robot.mechanisms.indexer.IndexerConstants;
import first.robot.mechanisms.indexer.IndexerIO;
import first.robot.mechanisms.indexer.IndexerIO.IndexerIOOutputMode;
import first.robot.mechanisms.magicCarpet.MagicCarpet;
import first.robot.mechanisms.magicCarpet.MagicCarpetIO;
import first.robot.mechanisms.magicCarpet.MagicCarpetIO.MagicCarpetIOOutputMode;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.shooter.ShooterIO;
import first.robot.mechanisms.shooter.ShooterIO.ShooterIOOutputMode;
import first.robot.mechanisms.shooter.ShooterIOSim;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.GyroIO;
import first.robot.mechanisms.swerve.ModuleIO;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.units.Units;

/**
 * Checks the Read, Process, Write, Execute loop: an action requested by an Orchestrator command
 * reaches the IO in the same loop, the most recent request wins, and idle commands take over when
 * a command ends.
 */
class RequestedStateTest {
  /** Remembers the last outputs the indexer IO was asked to execute. */
  private static class RecordingIndexerIO implements IndexerIO {
    IndexerIOOutputMode mode;
    double volts;

    @Override
    public void applyOutputs(IndexerIOOutputs outputs) {
      mode = outputs.mode;
      volts = outputs.targetVolts;
    }
  }

  private static class RecordingRollerIO implements IntakeRollerIO {
    RollerIOOutputMode mode;
    double volts;

    @Override
    public void applyOutputs(IntakeRollerIOOutputs outputs) {
      mode = outputs.mode;
      volts = outputs.targetVolts;
    }
  }

  private static class RecordingExtendIO extends IntakeExtendIOSim {
    ExtendIOOutputMode mode;
    double position;
    double volts;

    @Override
    public void applyOutputs(IntakeExtendIOOutputs outputs) {
      mode = outputs.mode;
      position = outputs.targetPosition;
      volts = outputs.targetVolts;
      super.applyOutputs(outputs);
    }
  }

  private static class RecordingShooterIO extends ShooterIOSim {
    ShooterIOOutputMode mode;
    double volts;

    @Override
    public void applyOutputs(ShooterIOOutputs outputs) {
      mode = outputs.mode;
      volts = outputs.targetVolts;
      super.applyOutputs(outputs);
    }
  }

  private static class RecordingMagicCarpetIO implements MagicCarpetIO {
    MagicCarpetIOOutputMode mode;

    @Override
    public void applyOutputs(MagicCarpetIOOutputs outputs) {
      mode = outputs.mode;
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
  private static Orchestrator orchestrator;

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    scheduler = Scheduler.getDefault();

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
    orchestrator =
        new Orchestrator(drive, magicCarpet, shooter, indexer, intake, new CommandGamepad(0));

    shooter.setDefaultCommand(orchestrator.shooterIdle());
    intake.setDefaultCommand(orchestrator.intakeIdle());
    indexer.setDefaultCommand(orchestrator.indexerIdle());
    magicCarpet.setDefaultCommand(orchestrator.magicCarpetIdle());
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

  /** One robot loop, in the same order as Robot.robotPeriodic(). */
  private static void loop() {
    scheduler.run();
    if (!RobotState.isEnabled()) {
      orchestrator.requestIdleStates();
    }
    intake.applyOutputs();
    shooter.applyOutputs();
    magicCarpet.applyOutputs();
    indexer.applyOutputs();
  }

  private static void loop(int times) {
    for (int i = 0; i < times; i++) {
      loop();
    }
  }

  @Test
  void requestIsExecutedInTheSameLoop() {
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);

    Command run = orchestrator.runIndexer();
    scheduler.schedule(run);
    loop();
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(IndexerConstants.FEEDUP_VOLT, indexerIO.volts);

    scheduler.cancel(run);
    loop();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode, "idle takes over after cancel");
  }

  @Test
  void mostRecentRequestWins() {
    scheduler.schedule(orchestrator.runIndexer());
    loop();
    scheduler.schedule(orchestrator.reverseIndexer());
    loop();
    assertEquals(IndexerIOOutputMode.VOLTAGE, indexerIO.mode);
    assertEquals(-IndexerConstants.FEEDUP_VOLT, indexerIO.volts);

    indexer.feed();
    indexer.stop();
    indexer.applyOutputs();
    assertEquals(IndexerIOOutputMode.STOP, indexerIO.mode);
  }

  @Test
  void shooterVelocityRequestBecomesVoltage() throws InterruptedException {
    Command spinUp = orchestrator.spinUpShooter(1000);
    scheduler.schedule(spinUp);
    loop(3);
    assertEquals(ShooterIOOutputMode.VELOCITY, shooterIO.mode);
    assertTrue(shooterIO.volts > 0.0, "controller should command a positive voltage");
    assertEquals(1000.0, shooter.getSetpoint().in(Units.RPM), 1e-6);

    // The setpoint ramp runs on the real clock, so give it real time to finish.
    for (int i = 0; i < 400 && !shooter.isAtSetpoint(); i++) {
      Thread.sleep(5);
      loop();
    }
    assertTrue(shooter.isAtSetpoint(), "sim flywheel should reach the setpoint");

    scheduler.cancel(spinUp);
    loop();
    assertEquals(ShooterIOOutputMode.STOP, shooterIO.mode);
    assertEquals(0.0, shooter.getSetpoint().in(Units.RPM), 1e-9);
  }

  @Test
  void intakeSequenceExtendsThenRunsRollers() {
    Command command = orchestrator.intake();
    scheduler.schedule(command);
    loop();
    assertEquals(ExtendIOOutputMode.POSITION, extendIO.mode);
    assertEquals(IntakeConstants.EXTEND_POS, extendIO.position);
    assertEquals(RollerIOOutputMode.STOP, rollerIO.mode, "rollers wait for the arm");

    for (int i = 0; i < 2000 && !intake.isIntaking(); i++) {
      loop();
    }
    loop();
    assertTrue(intake.atPosition(IntakeConstants.EXTEND_POS));
    assertEquals(RollerIOOutputMode.VOLTAGE, rollerIO.mode);
    assertTrue(rollerIO.volts > 0.0);

    scheduler.cancel(command);
    loop();
    assertEquals(RollerIOOutputMode.STOP, rollerIO.mode, "idle stops the rollers");
    assertEquals(ExtendIOOutputMode.POSITION, extendIO.mode, "idle keeps holding the arm");
    assertFalse(intake.isIntaking());
  }

  @Test
  void rawVoltageOnTheArmStopsWhenTheCommandEnds() {
    Command command = orchestrator.runIntakeExtendVolts(4);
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
    scheduler.schedule(orchestrator.runIndexer());
    scheduler.schedule(orchestrator.extendToAngleAndIntake(IntakeConstants.EXTEND_POS));
    scheduler.schedule(orchestrator.spinUpShooter(1000));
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
  void magicCarpetFollowsItsCondition() {
    boolean[] shouldRun = {false};
    scheduler.schedule(orchestrator.runMagicCarpetWhile(() -> shouldRun[0]));
    loop();
    assertEquals(MagicCarpetIOOutputMode.STOP, magicCarpetIO.mode);
    shouldRun[0] = true;
    loop();
    assertEquals(MagicCarpetIOOutputMode.DUTY_CYCLE, magicCarpetIO.mode);
  }
}
