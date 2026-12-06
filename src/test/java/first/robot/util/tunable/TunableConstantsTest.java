package first.robot.util.tunable;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import first.robot.mechanisms.shooter.ShooterConstants;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

class TunableConstantsTest {
  static final class ExampleConstants {
    @Tunable static double VOLTS = 6.0;
    @Tunable static int COUNT = 3;
    @Tunable static boolean ENABLED = false;

    @Tunable(key = "Renamed")
    static double CUSTOM_KEY = 1.0;

    static double NOT_TAGGED = 9.0;
  }

  static final class OtherConstants {
    @Tunable static double VALUE = 1.0;
  }

  static final class WatchedConstants {
    @Tunable static double GAIN = 1.0;
    @Tunable static double OTHER = 1.0;
  }

  static final class RetryConstants {
    @Tunable static double GAIN = 1.0;
  }

  @Tunable
  static final class TaggedConstants {
    static double SPEED = 2.0;
    static int STEPS = 4;
    static boolean REVERSED = false;
    static final double FIXED = 5.0;
    static String LABEL = "not a number";
  }

  @Tunable
  static final class UnitConstants {
    static Time TIMEOUT = Seconds.of(2.0);
    static AngularVelocity SPEED = RPM.of(1100);
    static final Voltage FIXED = Volts.of(3.0);
  }

  static final class OffConstants {
    @Tunable static double VALUE = 1.0;
  }

  static final class FinalConstants {
    @Tunable static final double VALUE = 1.0;
  }

  static final class WrongTypeConstants {
    @Tunable static String VALUE = "no";
  }

  private static final NetworkTableInstance nt = NetworkTableInstance.getDefault();

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    TunableConstants.register(
        true,
        ExampleConstants.class,
        OtherConstants.class,
        WatchedConstants.class,
        RetryConstants.class);
  }

  private static void editFromDashboard(Runnable edit) {
    edit.run();
    nt.flushLocal();
    TunableConstants.pollForTesting();
    TunableConstants.update();
  }

  @Test
  void publishesTaggedFieldsWithTheirCodedValues() {
    assertEquals("/Tuning/Example/VOLTS", TunableConstants.keyFor(ExampleConstants.class, "VOLTS"));
    assertTrue(nt.getEntry("/Tuning/Example/COUNT").exists());
    assertTrue(nt.getEntry("/Tuning/Example/ENABLED").exists());
    assertTrue(nt.getEntry("/Tuning/Example/Renamed").exists());
    assertFalse(nt.getEntry("/Tuning/Example/CUSTOM_KEY").exists());
    assertFalse(nt.getEntry("/Tuning/Example/NOT_TAGGED").exists());
    assertEquals(1.0, nt.getEntry("/Tuning/Example/Renamed").getDouble(-1));
  }

  @Test
  void dashboardEditsReachTheConstant() {
    editFromDashboard(
        () -> {
          nt.getEntry("/Tuning/Example/VOLTS").setDouble(7.5);
          nt.getEntry("/Tuning/Example/COUNT").setDouble(4.6);
          nt.getEntry("/Tuning/Example/ENABLED").setBoolean(true);
        });

    assertEquals(7.5, ExampleConstants.VOLTS);
    assertEquals(5, ExampleConstants.COUNT, "ints are rounded");
    assertTrue(ExampleConstants.ENABLED);
    assertEquals(9.0, ExampleConstants.NOT_TAGGED);
  }

  @Test
  void watchdogAppliesAWatchedValueOnceWhenItChanges() {
    int[] applied = {0};
    TunableWatchdog.watch("Test", () -> new double[] {WatchedConstants.GAIN}, () -> applied[0]++);
    TunableConstants.update();
    assertEquals(0, applied[0], "the values at registration count as applied");

    editFromDashboard(() -> nt.getEntry("/Tuning/Watched/GAIN").setDouble(2.0));
    assertEquals(2.0, WatchedConstants.GAIN);
    assertEquals(1, applied[0], "applied in the loop the edit arrived");
    TunableConstants.update();
    TunableConstants.update();
    assertEquals(1, applied[0], "applied once");

    editFromDashboard(() -> nt.getEntry("/Tuning/Watched/OTHER").setDouble(7.0));
    assertEquals(7.0, WatchedConstants.OTHER);
    assertEquals(1, applied[0], "an unwatched constant applies nothing");

    editFromDashboard(() -> nt.getEntry("/Tuning/Watched/GAIN").setDouble(2.0));
    assertEquals(1, applied[0], "the same value applies nothing");
  }

  @Test
  void watchdogRetriesARefusedValueOnceASecond() {
    int[] attempts = {0};
    boolean[] accept = {false};
    TunableWatchdog.watch(
        "Refusing device",
        () -> new double[] {RetryConstants.GAIN},
        () -> {
          attempts[0]++;
          return accept[0];
        });

    editFromDashboard(() -> nt.getEntry("/Tuning/Retry/GAIN").setDouble(5.0));
    assertEquals(1, attempts[0]);
    for (int i = 0; i < 10; i++) {
      TunableConstants.update();
    }
    assertEquals(1, attempts[0], "not retried every loop");

    accept[0] = true;
    for (int i = 0; i < 60; i++) {
      TunableConstants.update();
    }
    assertEquals(2, attempts[0], "retried a second later, then done");
  }

  @Test
  void aTaggedClassIsFoundAndEveryNonFinalNumberInItIsTunable() {
    TunableConstants.registerAll(true, TunableConstantsTest.class);

    assertTrue(nt.getEntry("/Tuning/Tagged/SPEED").exists());
    assertTrue(nt.getEntry("/Tuning/Tagged/STEPS").exists());
    assertTrue(nt.getEntry("/Tuning/Tagged/REVERSED").exists());
    assertFalse(nt.getEntry("/Tuning/Tagged/FIXED").exists(), "final stays fixed");
    assertFalse(nt.getEntry("/Tuning/Tagged/LABEL").exists(), "not a type the dashboard edits");

    editFromDashboard(() -> nt.getEntry("/Tuning/Tagged/SPEED").setDouble(3.5));
    assertEquals(3.5, TaggedConstants.SPEED);
  }

  @Test
  void measuresAreTunedInTheUnitTheyWereWrittenIn() {
    TunableConstants.register(true, UnitConstants.class);
    String timeout = TunableConstants.keyFor(UnitConstants.class, "TIMEOUT");
    String speed = TunableConstants.keyFor(UnitConstants.class, "SPEED");
    assertTrue(timeout.startsWith("/Tuning/Unit/TIMEOUT ("), timeout);
    assertEquals(2.0, nt.getEntry(timeout).getDouble(-1));
    assertEquals(1100.0, nt.getEntry(speed).getDouble(-1), "shown in RPM, not radians per second");
    assertFalse(
        nt.getEntry(TunableConstants.keyFor(UnitConstants.class, "FIXED")).exists(),
        "final stays fixed");

    editFromDashboard(
        () -> {
          nt.getEntry(timeout).setDouble(3.5);
          nt.getEntry(speed).setDouble(1250);
        });
    assertEquals(3.5, UnitConstants.TIMEOUT.in(Seconds), 1e-9);
    assertEquals(1250.0, UnitConstants.SPEED.in(RPM), 1e-9);
  }

  @Test
  void theRobotsConstantsClassesAreFoundWithoutBeingListed() {
    TunableConstants.registerAll(true, first.robot.Robot.class);

    for (String key :
        new String[] {
          "/Tuning/Indexer/FEEDUP_VOLTS",
          "/Tuning/Intake/PID_P",
          TunableConstants.keyFor(ShooterConstants.class, "FEED_SPINUP_TIMEOUT"),
          "/Tuning/Drive/HEADING_KP",
          "/Tuning/DriveToPose/DRIVE_KP"
        }) {
      assertTrue(nt.getEntry(key).exists(), key);
    }
    assertFalse(nt.getEntry("/Tuning/Drive/TRACK_WIDTH").exists());
  }

  @Test
  void classesAreAlsoFoundInsideAJar() throws Exception {
    java.nio.file.Path jar = java.nio.file.Files.createTempFile("robot", ".jar");
    try (var out = new java.util.jar.JarOutputStream(java.nio.file.Files.newOutputStream(jar))) {
      for (String name :
          new String[] {
            "first/robot/Robot.class",
            "first/robot/mechanisms/indexer/IndexerConstants.class",
            "first/robot/deploy.txt",
            "org/other/Thing.class"
          }) {
        out.putNextEntry(new java.util.jar.JarEntry(name));
        out.closeEntry();
      }
    }
    assertEquals(
        java.util.List.of("first.robot.Robot", "first.robot.mechanisms.indexer.IndexerConstants"),
        TunableConstants.classNamesIn(jar, "first.robot"));
    java.nio.file.Files.delete(jar);
  }

  @Test
  void tuningModeOffPublishesNothing() {
    TunableConstants.register(false, OffConstants.class);
    assertFalse(nt.getEntry("/Tuning/Off/VALUE").exists());
    assertEquals(1.0, OffConstants.VALUE);
  }

  @Test
  void rejectsFinalAndUnsupportedFields() {
    assertThrows(
        IllegalStateException.class, () -> TunableConstants.register(true, FinalConstants.class));
    assertThrows(
        IllegalStateException.class,
        () -> TunableConstants.register(true, WrongTypeConstants.class));
  }
}
