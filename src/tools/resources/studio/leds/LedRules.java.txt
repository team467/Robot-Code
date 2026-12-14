package first.robot.mechanisms.leds;

import first.robot.Robot;

public final class LedRules {
  private LedRules() {}

  public static void add(Leds leds, Robot robot) {
    leds.when("Disabled", Leds::disabled, Leds.breathe("#d9a441", 3.0));
    leds.when("Autonomous", Leds::autonomous, Leds.rainbow(2.0));
    leds.when("Teleop", Leds::always, Leds.solid("#7fa37a"));
  }
}
