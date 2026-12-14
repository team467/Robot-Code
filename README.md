# Robot Code

WPILib 2027 (alpha), Commands V3, AdvantageKit. Java 25.

## How one loop works

Every loop, `Robot.robotPeriodic()` does the same four things in order:

1. **Read** – tunable values are refreshed from the dashboard and each mechanism reads its inputs.
2. **Process** – the scheduler runs the commands. A command never touches hardware; it only tells a
   mechanism what it wants ("feed", "go to this angle", "spin at 1200 RPM"). The most recent
   request wins.
3. **Write** – every mechanism sends its current request to its IO layer once.
4. **Log** – inputs, requests and outputs are logged.

A request made in a loop reaches the hardware in that same loop.

**No command, no motion.** Each mechanism has an idle default command that stops it. When the
command using a mechanism ends, the idle command takes over.

**Disabled.** While the robot is disabled every mechanism is sent its stop request regardless of
what commands asked for. A mechanism that should hold its position while disabled can override
`disabledRequest`.

## Layout

| Where | What |
| --- | --- |
| `src/main/java/first/robot/Robot.java` | Builds the mechanisms, sets default commands, runs the loop |
| `mechanisms/<name>/` | One folder, three files per mechanism: `<Name>.java` (the mechanism, with its commands in `<Name>.Commands`), `<Name>IO.java` (the hardware interface, with `Real` and `Sim` versions inside), `<Name>Constants.java` |
| `mechanisms/framework/` | Shared base classes: requests, applying outputs, the ownership check |
| `commands/CommandFactory.java` | Commands that use more than one mechanism, and access to every mechanism's commands: `commands.climber.run()` |
| `commands/CommandHelpers.java` | `run`, `goTo`, `reach`, `repeat` – the building blocks for mechanism commands |
| `commands/auto/` | `Autos.java` (the routines) and `AutoScript.java` (the words a routine is written in) |
| `opmodes/` | Teleop button bindings and autonomous op modes |
| `util/tunable/` | Dashboard-tunable constants |
| `src/tools/` | Generators and helper tools (see Tools) |
| `src/test/` | Simulation tests |

## Adding things

### A mechanism

```bash
./gradlew newSubsystem -Psubsystem=Climber -Pmotor=sparkmax -Pcontrol=position
```

`motor` is `sparkmax` or `talonfx`.

| `control` | What it does | Use for |
| --- | --- | --- |
| `voltage` | Runs the motor at a set power | Intakes, simple rollers |
| `position` | Moves to a target and holds it | Elevators, arms, pivots |
| `velocity` | Holds a target speed (rotations per second) | Flywheels, feeders |

`-Pfeedforward=` adds the voltage you already know the mechanism needs, so the PID gains only
correct what is left: `simple` (friction, plus speed for velocity control) or `elevator` (friction
and gravity; position control only). The gains appear in the constants file as `FEEDFORWARD_KS`,
`FEEDFORWARD_KV` and `FEEDFORWARD_KG`, all in volts.

`-PgearRatio=12.5` sets `GEAR_RATIO` in the constants file: motor turns for one turn of the
mechanism. Positions, speeds, targets and tolerances are then measured at the mechanism. The PID
and feedforward gains stay per motor turn, so changing the ratio later does not undo tuning.

`-PslewRate=24` adds a slew rate limiter to voltage requests: `VOLTAGE_SLEW_RATE` in the constants
file is the most the voltage may change, in volts per second (24 takes half a second to go from 0
to 12 V). Leave it out, or give 0, for no limiter.

Add `-Pmotors=2` (up to
4) when several motors drive the same thing: the first motor is controlled, the others follow it,
and each gets its own CAN ID and a constant to reverse it. This creates
`mechanisms/climber/` (`Climber.java`, `ClimberIO.java`, `ClimberConstants.java`) and wires it into
`Robot.java`, `Schematic.java`, `CommandFactory.java` and the tests. Commit your work before running
it so the changes are easy to review.

### A sensor

```bash
./gradlew addSensor -Psubsystem=Intake -Psensor=BeamBreak -Ptype=digital -Pchannel=2
```

adds a digital input (limit switch, beam break) or, with `-Ptype=analog`, an analog input
(potentiometer, distance sensor) to an existing mechanism. The port goes in `Schematic.java`, the
reading is logged with the mechanism's other inputs, and the mechanism gets a method to read it:
`intake.beamBreak()` or `intake.distanceVolts()`. In simulation, set `beamBreak` on the `Sim` IO to
fake the sensor.

### A command

Single-mechanism commands go in the `Commands` class inside that mechanism's file
(`Climber.Commands` in `Climber.java`):

```java
public Command run() {
  return CommandHelpers.run(climber, "Climber.Run", climber::run);
}
```

- `CommandHelpers.run(mechanism, name, request)` – repeat the request every loop until interrupted.
- `CommandHelpers.goTo(mechanism, name, request)` – the same, but it finishes once the mechanism
  reaches the requested state.
- `reach(coroutine, mechanism, request)` – make the request and wait until the mechanism gets there.
  The variant with a timeout returns `false` if it gave up.
- `repeat(coroutine, action)` – repeat inside a longer command.

Commands that coordinate several mechanisms go in `CommandFactory.java`.

Every mechanism also has `untilAtRequestedState()`, a command that waits until the mechanism has
reached whatever was last asked of it, without taking the mechanism away from the command that
is holding it. In `CommandFactory`:

```java
public Command scoreHigh() {
  return Command.sequence(elevator.L2(), elevator.untilAtRequestedState(), claw.release())
      .named("ScoreHigh");
}
```

If a command should itself finish on arrival, write it with `reach` instead and no separate wait
is needed.

### Swerve or tank

`Constants.TANK_DRIVE` chooses the drivetrain (also switchable on Robot Studio's Drive page).
Tank is two SparkMax motors per side with arcade control (left stick forward and back, right
stick turns), using the same deadband and response curve settings as swerve. Position tracking
and vision corrections work on tank; path-following autos and drive-to-pose are swerve only. Set
the four `TANK_..._CAN_ID`s and check `TankConstants` (gear ratio, wheel radius, inversions)
before driving.

### An autonomous routine

```bash
./gradlew newAuto
```

asks questions and writes the routine into `Autos.java`. Routines are written with `AutoScript`:

| Call | Meaning |
| --- | --- |
| `auto.run(command)` / `auto.run(command, seconds)` | Do this and wait for it (give up after `seconds`) |
| `auto.runWhile(main, alongside...)` | Run together; when the first one finishes, the rest stop |
| `auto.start(command...)` | Start in the background and move on |
| `auto.pause(seconds)` | Wait |
| `auto.step(name, timeline)` | A small timeline to use inside `runWhile` |
| `auto.hold()` | Wait until the routine ends |

**The carry-over rule.** A routine itself only controls the drive. Every other mechanism
stops (idle) unless the routine has started something on it. Something started with
`auto.start(...)` keeps running until another command is started on the same mechanism or the
routine ends. So if a mechanism should keep running across two steps, the routine says so:

```java
auto.start(commands.climber.run());
auto.run(commands.drive.followPath("Example"), 5.0);
auto.pause(1.0);
```

To stop something mid-routine, start another command on that mechanism (for example its idle
command).

### A tunable constant

Put `@Tunable` on a constants class (all its non-final static fields) or on single fields:

```java
@Tunable
public final class ClimberConstants {
  public static double RUN_VOLTS = 6.0;
}
```

The value appears on the dashboard under `/Tuning/<Class>/<FIELD>` and changes take effect in the
next loop, including in commands that are already running. Supported types are `double`, `int`,
`boolean` and WPILib unit types (`Time`, `AngularVelocity`, ...). A unit value is edited as a number
in the unit of its default, and the unit is part of the name, for example
`/Tuning/Climber/TIMEOUT (Second)`.

Values that must be pushed to a motor controller (PID gains and similar) are registered with
`TunableWatchdog.watch(...)`, which re-applies the configuration when they change and retries if the
controller did not accept it.

## Ownership warning (simulation and tests only)

If a command sends a request to a mechanism it does not require, a warning is printed once:

```
Command "Test.Unowned" sent a request to Climber without requiring it
```

It means two commands could be fighting over that mechanism without the scheduler knowing. Fix it by
building the command with `mechanism.run(...)` / `CommandHelpers.run(mechanism, ...)`, or by running the request
through one of the mechanism's own commands. The check does not run on the real robot.

## Build, test, tools

```bash
./gradlew build
```

checks formatting, compiles and runs the tests.

```bash
./gradlew spotlessApply
```

fixes formatting.

```bash
./gradlew run
```

runs the robot in simulation.

```bash
./gradlew canIds
```

lists CAN IDs; `-Pdevice=NAME -Probot=comp2026 -Pid=12` changes one.

```bash
./gradlew studio
```

opens Robot Studio, a page in your browser for editing settings without hunting through files.
Stop it with Ctrl+C.

| Page | What it does |
| --- | --- |
| Mechanisms | Every mechanism's constants with an explanation of each, plus forms that create a new mechanism (`newSubsystem`) and add a sensor to one (`addSensor`) |
| Drive | Swerve or tank, the joystick response curve (deadband, exponent, top speed) drawn as a graph, and the drive settings |
| Field poses | The poses in `constants/FieldConstants.java` on a top view of the field. Positions are measured from the field centre (x to the right, y up). Drag one to move it, type exact numbers, or add a new pose |
| Buttons | Which controller button runs which command; adds and removes lines in `TeleopBindings.java` |
| Path events | Event markers and named commands used by the PathPlanner files, and whether the code gives each a command. Binding one writes a line into `commands/auto/PathEvents.java` |
| LEDs | Rules for the addressable LED strip: when a state is reached (robot mode, or any yes/no reading of a mechanism), show a pattern. Edits `mechanisms/leds/LedRules.java` |
| Command builder | Combines commands from `CommandFactory` into a new sequence or parallel group and writes it back into `CommandFactory`. When a command needs a value it lists every constant and static method in the code that gives that type |
| CAN IDs | Every device's ID on each robot, with clashes highlighted |
| Live tuning | Connects to the running robot or simulator, lets you change tunables, and writes the values you like back into the code |

Nothing is written until you review the changed lines and press save. The page only edits plain
values (`= 30;`, `= true;`, `= Inches.of(2.0);`); anything computed is shown but left for you to
edit in the file. It runs only on your own computer and needs no internet.

The tools are also available in VS Code under Terminal > Run Task.

## Robot checklist

The following has only been verified in simulation. Check each on the real robot:

- [ ] **Disable.** Disable mid-action: every mechanism stops and nothing resumes on re-enable.
- [ ] **Aligned / aimed flags.** Drive to the same kind of target twice in a row from different
      places: the second one does not finish instantly.
- [ ] **Follower motors.** For a mechanism generated with `-Pmotors=2` or more: every motor turns,
      in the right direction, and the followers still follow after a brownout.
- [ ] **Tunables with units.** Change a tunable that has a unit from the dashboard while a command
      that uses it is running, and see it take effect.
