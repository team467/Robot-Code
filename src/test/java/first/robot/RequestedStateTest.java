package first.robot;

import static first.robot.commands.CommandHelpers.reach;
import static first.robot.commands.CommandHelpers.repeat;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.commands.CommandHelpers;
import first.robot.example.Example;
import first.robot.example.ExampleConstants;
import first.robot.example.ExampleIO;
import first.robot.example.ExampleIO.ExampleMode;
import first.robot.mechanisms.framework.Ownership;
import first.robot.mechanisms.framework.StateComponent;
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

class RequestedStateTest {
  private static class RecordingIO extends ExampleIO.Sim {
    ExampleMode mode;
    double position;
    double volts;
    int calls;

    @Override
    public void applyOutputs(ExampleIO.ExampleRequest request) {
      mode = request.mode();
      position = request.targetPosition();
      volts = request.targetVolts();
      calls++;
      super.applyOutputs(request);
    }
  }

  private static final RecordingIO io = new RecordingIO();

  private static Scheduler scheduler;
  private static Example example;
  private static Example.Commands commands;

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    scheduler = Scheduler.getDefault();
    TunableConstants.register(ExampleConstants.class);

    example = new Example(io);
    commands = new Example.Commands(example);
    example.setDefaultCommand(commands.idle());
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
    assertEquals(ExampleMode.STOP, io.mode);

    Command run = commands.run();
    scheduler.schedule(run);
    loop();
    assertEquals(ExampleMode.VOLTAGE, io.mode);
    assertEquals(ExampleConstants.RUN_VOLTS, io.volts);

    scheduler.cancel(run);
    loop();
    assertEquals(ExampleMode.STOP, io.mode, "idle takes over after cancel");
  }

  @Test
  void theIOGetsExactlyOneRequestPerLoop() {
    scheduler.schedule(commands.run());
    int before = io.calls;
    loop(5);
    assertEquals(before + 5, io.calls);
  }

  @Test
  void mostRecentRequestWins() {
    scheduler.schedule(commands.run());
    loop();
    scheduler.schedule(commands.reverse());
    loop();
    assertEquals(ExampleMode.VOLTAGE, io.mode);
    assertEquals(-ExampleConstants.RUN_VOLTS, io.volts);

    scheduler.schedule(
        example
            .run(
                coroutine ->
                    repeat(
                        coroutine,
                        () -> {
                          example.run();
                          example.stop();
                        }))
            .named("Test.TwoRequests"));
    loop();
    assertEquals(ExampleMode.STOP, io.mode, "the last request in a loop is the one sent");
  }

  @Test
  void atRequestedStateFollowsTheMostRecentRequest() {
    assertTrue(example.atRequestedState(), "stopped has no target to reach");

    double target = example.getPosition() + 2.0;
    Command move =
        example
            .run(coroutine -> reach(coroutine, example, () -> example.setPosition(target)))
            .named("Test.Move");
    scheduler.schedule(move);
    loop();
    assertEquals(ExampleMode.POSITION, io.mode);
    assertEquals(target, io.position);
    assertFalse(example.atRequestedState(), "not there in the loop the request was made");
    assertTrue(scheduler.isRunning(move));

    for (int i = 0; i < 200 && scheduler.isRunning(move); i++) {
      loop();
    }
    assertFalse(scheduler.isRunning(move), "the command ends once the target is reached");
    assertEquals(target, example.getPosition(), ExampleConstants.POSITION_TOLERANCE);
  }

  @Test
  void disablingStopsTheMechanism() {
    scheduler.schedule(commands.run());
    loop();
    assertEquals(ExampleMode.VOLTAGE, io.mode);

    setEnabled(false);
    loop();
    assertEquals(ExampleMode.STOP, io.mode);

    setEnabled(true);
    loop();
    assertEquals(ExampleMode.STOP, io.mode, "nothing resumes on re-enable");
  }

  @Test
  void requestWithoutRequiringTheMechanismWarnsOnce() {
    int before = Ownership.warnings().size();
    scheduler.schedule(commands.run());
    loop(3);
    assertEquals(before, Ownership.warnings().size(), "the owner is not flagged");

    scheduler.cancelAll();
    scheduler.schedule(
        Command.noRequirements(coroutine -> repeat(coroutine, example::run)).named("Test.Unowned"));
    loop(3);
    assertEquals(before + 1, Ownership.warnings().size(), "warned once, not every loop");
    assertTrue(Ownership.warnings().get(before).contains("Test.Unowned"));
    assertTrue(Ownership.warnings().get(before).contains("Example"));
  }

  @Test
  void dashboardChangeReachesARunningCommand() {
    double original = ExampleConstants.RUN_VOLTS;
    scheduler.schedule(commands.run());
    loop();
    assertEquals(original, io.volts);

    setFromDashboard(ExampleConstants.class, "RUN_VOLTS", 7.5);
    loop();
    assertEquals(7.5, ExampleConstants.RUN_VOLTS);
    assertEquals(7.5, io.volts, "the running command picks up the new voltage");

    setFromDashboard(ExampleConstants.class, "RUN_VOLTS", original);
    loop();
    assertEquals(original, io.volts);
  }

  @Test
  void untilAtRequestedStateWaitsWithoutTakingTheMechanism() {
    Command holder =
        example.run(coroutine -> repeat(coroutine, () -> example.setPosition(40.0))).named("Hold");
    Command wait = commands.untilAtRequestedState();
    scheduler.schedule(holder);
    loop();
    scheduler.schedule(wait);
    loop();
    assertTrue(scheduler.isRunning(wait), "still moving");
    assertTrue(scheduler.isRunning(holder), "waiting does not interrupt the holder");

    loop(400);
    assertFalse(scheduler.isRunning(wait), "arrived");
    assertTrue(scheduler.isRunning(holder));
  }

  @Test
  void runKeepsGoingAndGoToFinishesOnArrival() {
    Command run = CommandHelpers.run(example, "Test.Run", () -> example.setPosition(40.0));
    scheduler.schedule(run);
    loop(400);
    assertTrue(example.atRequestedState());
    assertTrue(scheduler.isRunning(run), "run only ends when interrupted");

    Command goTo = CommandHelpers.goTo(example, "Test.GoTo", () -> example.setPosition(0.0));
    scheduler.schedule(goTo);
    loop();
    assertFalse(scheduler.isRunning(run), "interrupted by the next command");
    assertTrue(scheduler.isRunning(goTo), "still moving");
    loop(400);
    assertFalse(scheduler.isRunning(goTo), "finished once it arrived");
  }

  @Test
  void whenReadyHoldsThenRunsTheNextStepAndLetsGoAfterwards() {
    Command holder =
        example.run(coroutine -> repeat(coroutine, () -> example.setPosition(40.0))).named("Hold");
    boolean[] started = {false};
    Command next =
        Command.noRequirements(
                coroutine -> {
                  started[0] = true;
                  coroutine.yield();
                  coroutine.yield();
                })
            .named("Next");
    Command packaged = commands.whenReady(holder, next);
    scheduler.schedule(packaged);
    loop(3);
    assertTrue(scheduler.isRunning(holder), "holding while it moves");
    assertFalse(started[0], "the next step waits until the mechanism arrives");

    loop(400);
    assertTrue(started[0], "arrived, so the next step ran");
    assertFalse(scheduler.isRunning(packaged), "finished with the next step");
    assertFalse(scheduler.isRunning(holder), "the hold is released when the package ends");
  }
}
