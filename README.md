# 2027 robot code

WPILib 2027 alpha 8, Commands V3 (coroutines) and AdvantageKit logging, with a
Read → Process → Write → Execute loop.

## The loop

`Robot.robotPeriodic()` runs these steps every 20 ms, in this order:

1. **Read** – dashboard changes are copied into the `@Tunable` constants, then every mechanism
   reads its sensors (`updateInputs()`), which AdvantageKit logs.
2. **Process** – the scheduler runs the commands. A command calls a mechanism's *action*
   (`indexer.feed()`, `intake.setExtendPosition(...)`), which only stores a requested state.
3. **Write and execute** – each mechanism's `applyOutputs()` sends its most recently requested
   state to the hardware.

So within one loop every decision is made from the same sensor readings, and the last request wins.

## Where things live

| Path (under `src/main/java/first/robot`) | What it is |
| --- | --- |
| `Robot.java` | Builds everything, registers op modes, runs the loop |
| `RobotCommands.java` | **Every command.** Mechanisms expose actions; this turns them into commands |
| `opmodes/` | Teleop bindings and autonomous op modes. They only call `RobotCommands` commands |
| `commands/auto/` | Autonomous routines |
| `mechanisms/<name>/` | One folder per mechanism: the mechanism, its IO interface, real and sim IO, constants |
| `mechanisms/framework/` | The shared plumbing every mechanism builds on: `StateIO`, `StateComponent`, `StateMechanism`, `RequestedState` |
| `util/ShotTargeting.java` | Field zones and what to aim at from each |
| `util/tunable/` | `@Tunable` |
| `Schematic.java` | CAN IDs, one line per device |
| `Constants.java` | Robot selection, `TUNING_MODE` |

Each mechanism has the same shape:

- `FooIO` – an inputs class (what is read), a request record with a control-mode enum (what is
  written), and the `updateInputs()` / `applyOutputs()` it inherits from `StateIO`.
- `Foo` – extends `StateMechanism`, which stores the requested state, reads and logs the inputs
  and sends the request to the IO. `Foo` itself only has void action methods that call
  `write(...)`, and state getters.
- `FooIOSparkMax` / `FooIOTalonFX` and `FooIOSim` – the real and simulated hardware.

Every mechanism also has `atRequestedState()`: true once it has reached the target it was last
asked for (always true for open-loop requests such as a voltage). A command can request a state
and wait for it:

```java
reachOnce(coroutine, drive, () -> drive.followPath(path));
reach(coroutine, drive, () -> drive.alignTo(targetPose.get()));
```

`reachOnce` requests the state once and waits. `reach` requests it again every loop, for targets
that can move while the mechanism is on its way. Both are in `RobotCommands`.

### Writing an auto

Routines in `commands/auto/Autos.java` are written with the verbs in `AutoScript`:

| Verb | What it does |
| --- | --- |
| `auto.run(command)` | Runs the command and waits for it to finish |
| `auto.run(command, 3.0)` | Same, for at most 3 seconds |
| `auto.runWhile(main, 3.0, others...)` | Runs them together (main for at most 3 seconds) and stops them all when the first finishes |
| `auto.start(commands...)` | Starts them and carries on with the next line |
| `auto.pause(1.0)` | Waits while the started commands keep running |
| `auto.hold()` | Stays here until the auto ends |

```java
public Command example() {
  return routine(
      "Example",
      auto -> {
        auto.runWhile(commands.followPath("A-Cycle1"), 15.5, commands.extendAndIntake());
        aimAtHub(auto);
        auto.run(shootWhileAiming(0.4, 0.4), 1.6);
      });
}
```

`Drive` works the same way. Its requested state has a mode and the target for that mode, and
`Drive.applyOutputs()` runs the controller for the mode:

| Mode | Request | What `applyOutputs()` does |
| --- | --- | --- |
| `DRIVE` | `drive(fieldRelativeVelocity)` | drives at that velocity |
| `ALIGN` | `alignTo(pose)` | straight-line drive to the pose (`StraightDriveToPose`) |
| `FOLLOW` | `followPath(path)` | follows the PathPlanner path |
| `AIM` | `aim(fieldRelativeVelocity, heading)` | translates at the velocity, turns to the heading |
| `CHARACTERIZE` | `characterize(volts)` | open-loop voltage for feedforward characterization |

Requested velocities are field-relative; they are converted to robot-relative only in
`applyOutputs()`.

### Adding a mechanism

Three files in `mechanisms/foo/`. The indexer is the smallest real example.

**1. `FooIO`** – what is read, and what can be requested:

```java
public interface FooIO extends StateIO<FooIO.FooIOInputs, FooIO.FooRequest> {
  @AutoLog
  class FooIOInputs {
    public double appliedVolts = 0.0;
  }

  enum FooMode { VOLTAGE, STOP }

  record FooRequest(FooMode mode, double targetVolts) {
    public static final FooRequest STOP = new FooRequest(FooMode.STOP, 0.0);

    public static FooRequest volts(double volts) {
      return new FooRequest(FooMode.VOLTAGE, volts);
    }
  }
}
```

Give the record its own name (`FooRequest`, not `Request`): the name is what the log uses.

**2. `Foo`** – the actions commands can call:

```java
public class Foo extends StateMechanism<FooIOInputsAutoLogged, FooRequest> {
  public Foo(FooIO io) {
    super("Foo", io, new FooIOInputsAutoLogged(), FooRequest.STOP);
  }

  public void run()  { write(FooRequest.volts(FooConstants.RUN_VOLTS)); }
  public void stop() { write(FooRequest.STOP); }
}
```

The base class reads and logs the inputs under `Foo/`, logs the request as `Foo/Request`, and
sends it to the IO every loop; nothing needs adding to `Robot.robotPeriodic()`. Override
`periodic()` for per-loop work and `atRequestedState()` if a request has a target to reach.

**3. `FooIOSparkMax` and `FooIOSim`** – the hardware:

```java
@Override
public void applyOutputs(FooRequest request) {
  switch (request.mode()) {
    case VOLTAGE -> motor.setVoltage(request.targetVolts());
    case STOP -> motor.stopMotor();
  }
}
```

Then build it in `Robot` (real, sim and replay cases), add its commands to `RobotCommands`
including an idle command, set that as the default command in `Robot`, and stop it in
`RobotCommands.requestIdleStates()`.

## Tools

Project tools run from VS Code: **Terminal → Run Task** (or *Tasks: Run Task* in the Command
Palette). Each one is also a Gradle task, and their code is in `src/tools/java/tools`.

| Task | What it does | From a terminal |
| --- | --- | --- |
| Robot: New subsystem | Creates `mechanisms/<name>/` (IO, mechanism, sim IO, SparkMax or TalonFX IO, constants) and wires it into `Schematic`, `Robot`, `RobotCommands` and the tests | `./gradlew newSubsystem -Psubsystem=Climber -Pmotor=sparkmax -Pcontrol=voltage` |
| Robot: New auto | A menu in the terminal: pick steps (follow a path, drive to a pose, aim, shoot, wait, start or stop the intake and shooter) and it writes the routine into `Autos.java` and registers it as an op mode | `./gradlew newAuto --console=plain` |
| Robot: CAN IDs – list | Table of every device's CAN ID on each robot, with a warning if an ID is used twice | `./gradlew canIds` |
| Robot: CAN IDs – change | Changes one ID in `Schematic.java` | `./gradlew canIds -Pdevice=INDEXER_FEEDUP -Probot=comp2026 -Pid=12` |
| Robot: CAN IDs – add device | Adds a device to `Schematic.java` | `./gradlew canIds -Padd=CLIMBER -Pids=40,0,0` |

The tools write ordinary code that you can edit afterwards. A new subsystem starts with CAN ID 0
and default motor settings: set the ID with the CAN tool and check `<Name>Constants.java` before
running it on the robot. If a tool cannot find the place it needs to edit, it changes nothing in
the existing files and says what to add by hand.

To add a tool: write a class with a `main` method in `src/tools/java/tools`, add a `robotTool(...)`
line at the bottom of `build.gradle`, and a task in `.vscode/tasks.json`.

## Tunable constants

Put `@Tunable` above the constants class. That is all:

```java
@Tunable
public final class IntakeConstants {
  public static double EXTEND_POS = -13;            // can be changed from the dashboard
  public static final int EXTEND_LIMIT_ID = 0;      // final, so fixed
}
```

Every `static` `double`, `int` or `boolean` in the class that is not `final` is tunable. Make a
field `final` to keep it fixed. The class is found at startup; there is no list to add it to.

It is published at `/Tuning/<class name without "Constants">/<FIELD_NAME>`, for example
`/Tuning/Intake/EXTEND_POS`. In Elastic, open the topic list, find `Tuning`, and drag a value onto
the layout as a text field; typing a new number changes the constant on the robot.

- The class has to be under the `first.robot` package, which everything in this project is.
- Changes last until the code restarts. **Copy the values you want to keep back into the code.**
- Most values take effect straight away, even in a running command. Gains that live inside a motor
  controller (intake arm PID, swerve drive and turn gains) are sent to it as soon as they change,
  also while enabled; expect a brief loop hiccup at that moment.
- Something that has to be told when a constant changes (a motor controller, a PID controller
  object) registers once, next to the code that configures it. No field, method or periodic call
  is needed in the mechanism:

  ```java
  TunableWatchdog.watch("Intake arm", () -> new double[] {PID_P, PID_I, PID_D}, this::sendGains);
  ```

  `sendGains` runs when one of those values changes. If it returns `false` (the controller
  refused), a warning is shown and it is tried again a second later.
- Set `Constants.TUNING_MODE = false` for competition: nothing is published and every constant
  keeps its coded value.

Not tunable on purpose: CAN IDs, inversions, gear ratios, robot geometry, field positions, current
limits, PathPlanner gains and the timings inside autonomous routines.

## Building

```bash
./gradlew build
```

```bash
./gradlew spotlessApply
```

`build` compiles and runs the tests; `spotlessApply` formats the code (google-java-format).
