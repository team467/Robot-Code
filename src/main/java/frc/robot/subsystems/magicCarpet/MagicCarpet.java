package frc.robot.subsystems.magicCarpet;

import static frc.robot.subsystems.magicCarpet.MagicCarpetConstants.BELT_VOLTS;

import frc.lib.SubsystemBase;
import frc.lib.motors.SparkMaxMotor;
import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.epilogue.Logged;

/** The belt on the floor of the hopper. */
@Logged
public class MagicCarpet extends SubsystemBase {

  private final SparkMaxMotor motor = new SparkMaxMotor(MagicCarpetConstants.motor());

  public MagicCarpet() {
    motor.retuneOn(MagicCarpetConstants.class, MagicCarpetConstants::motor);
    setDefaultCommand(stop());
  }

  public Command feed() {
    return runRepeatedly(() -> motor.setVoltage(BELT_VOLTS)).named("Magic Carpet Run");
  }

  /** Runs only while the condition is true, otherwise stops. */
  public Command feedWhen(BooleanSupplier condition) {
    return runRepeatedly(
            () -> {
              if (condition.getAsBoolean()) {
                motor.setVoltage(BELT_VOLTS);
              } else {
                motor.stop();
              }
            })
        .named("Magic Carpet Run When Ready");
  }

  public Command reverse() {
    return runRepeatedly(() -> motor.setVoltage(BELT_VOLTS.times(-1)))
        .named("Magic Carpet Reverse");
  }

  public Command stop() {
    return runRepeatedly(motor::stop).named("Magic Carpet Stop");
  }
}
