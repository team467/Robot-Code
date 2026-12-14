package first.robot.mechanisms.leds;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Percent;
import static org.wpilib.units.Units.Seconds;

import first.robot.Schematic;
import first.robot.util.AllianceFlipUtil;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.hardware.led.LEDPattern.GradientType;
import org.wpilib.util.Color;

public class Leds {
  private record Rule(String name, BooleanSupplier condition, LEDPattern pattern) {}

  private static final Color BLACK = new Color(0, 0, 0);

  private final AddressableLED strip = new AddressableLED(Schematic.LED_PORT);
  private final AddressableLEDBuffer buffer = new AddressableLEDBuffer(LedsConstants.LENGTH);
  private final List<Rule> rules = new ArrayList<>();
  private String active = "Off";

  public Leds() {
    strip.setLength(LedsConstants.LENGTH);
  }

  public void when(String name, BooleanSupplier condition, LEDPattern pattern) {
    rules.add(new Rule(name, condition, pattern));
  }

  public void periodic() {
    LEDPattern pattern = LEDPattern.OFF;
    active = "Off";
    for (Rule rule : rules) {
      if (rule.condition().getAsBoolean()) {
        pattern = rule.pattern();
        active = rule.name();
        break;
      }
    }
    pattern.atBrightness(Percent.of(LedsConstants.BRIGHTNESS_PERCENT)).applyTo(buffer);
    strip.setData(buffer);
    Logger.recordOutput("Leds/Active", active);
  }

  public String active() {
    return active;
  }

  public Color colorAt(int index) {
    return new Color(buffer.getRed(index), buffer.getGreen(index), buffer.getBlue(index));
  }

  public static boolean always() {
    return true;
  }

  public static boolean disabled() {
    return RobotState.isDisabled();
  }

  public static boolean autonomous() {
    return RobotState.isAutonomousEnabled();
  }

  public static boolean teleop() {
    return RobotState.isTeleopEnabled();
  }

  public static boolean redAlliance() {
    return AllianceFlipUtil.shouldFlip();
  }

  public static LEDPattern solid(String color) {
    return LEDPattern.solid(color(color));
  }

  public static LEDPattern blink(String color, double seconds) {
    return solid(color).blink(Seconds.of(seconds / 2.0));
  }

  public static LEDPattern breathe(String color, double seconds) {
    return solid(color).breathe(Seconds.of(seconds));
  }

  public static LEDPattern rainbow(double seconds) {
    return LEDPattern.rainbow(255, 255).scrollAtRelativeVelocity(Hertz.of(1.0 / seconds));
  }

  public static LEDPattern chase(String color, double seconds) {
    return LEDPattern.gradient(GradientType.DISCONTINUOUS, color(color), BLACK, BLACK)
        .scrollAtRelativeVelocity(Hertz.of(1.0 / seconds));
  }

  public static LEDPattern gradient(String from, String to, double seconds) {
    return LEDPattern.gradient(GradientType.CONTINUOUS, color(from), color(to))
        .scrollAtRelativeVelocity(Hertz.of(1.0 / seconds));
  }

  private static Color color(String hex) {
    int rgb = Integer.parseInt(hex.substring(1), 16);
    return new Color((rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF);
  }
}
