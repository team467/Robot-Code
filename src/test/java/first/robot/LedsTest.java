package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.mechanisms.leds.Leds;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;

class LedsTest {
  @Test
  void theFirstRuleWhoseStateIsReachedSetsThePattern() {
    Leds leds = new Leds();
    AtomicBoolean ready = new AtomicBoolean(false);
    leds.when("Ready", ready::get, Leds.solid("#00ff00"));
    leds.when("Idle", Leds::always, Leds.solid("#ff0000"));

    leds.periodic();
    assertEquals("Idle", leds.active());
    assertTrue(leds.colorAt(0).red > 0.1);
    assertEquals(0.0, leds.colorAt(0).green, 1e-9);

    ready.set(true);
    leds.periodic();
    assertEquals("Ready", leds.active());
    assertTrue(leds.colorAt(0).green > 0.1);
    assertEquals(0.0, leds.colorAt(0).red, 1e-9);
  }
}
