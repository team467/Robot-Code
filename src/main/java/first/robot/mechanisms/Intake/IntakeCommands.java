package first.robot.mechanisms.intake;

import static first.robot.commands.CommandHelpers.*;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;

public class IntakeCommands {
  private final Intake intake;

  public IntakeCommands(Intake intake) {
    this.intake = intake;
  }

  private void holdExtend() {
    if (intake.isExtendInVoltageMode()) {
      intake.stopExtend();
    }
  }

  private void shakeIntakeForever(Coroutine coroutine, double center, double offset) {
    double target = center + offset;
    while (true) {
      intake.setExtendPosition(target);
      final double currentTarget = target;
      coroutine.waitUntil(
          () -> intake.atPosition(currentTarget, offset / 2.0),
          IntakeConstants.SHAKE_SWING_TIMEOUT);
      target = target > center ? center - offset : center + offset;
    }
  }

  private boolean slowCollapseIntake(Coroutine coroutine) {
    BooleanSupplier collapsed =
        () -> intake.atPosition(IntakeConstants.COLLAPSE_POS, IntakeConstants.SAFETY_TOLERANCE);
    intake.setExtendVolts(IntakeConstants.SLOW_VOLTS);
    coroutine.waitUntil(collapsed, IntakeConstants.SLOW_COLLAPSE_TIMEOUT);
    return collapsed.getAsBoolean();
  }

  public Command idle() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              holdExtend();
              coroutine.park();
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  private Command moveIntake(String name, DoubleSupplier position) {
    return hold(
        intake,
        name,
        () -> {
          intake.stopRollers();
          intake.setExtendPosition(position.getAsDouble());
        });
  }

  public Command extend() {
    return moveIntake("Intake.Extend", () -> IntakeConstants.EXTEND_POS);
  }

  public Command stow() {
    return moveIntake("Intake.Stow", () -> IntakeConstants.COLLAPSE_POS);
  }

  public Command extendToAngleAndIntake(DoubleSupplier position) {
    return hold(
        intake,
        "Intake.ExtendToAngleAndIntake",
        () -> {
          intake.setExtendPosition(position.getAsDouble());
          intake.runRollers();
        });
  }

  public Command extendAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.EXTEND_POS);
  }

  public Command funnelAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.FUNNEL_POS);
  }

  public Command collapseAndIntake() {
    return extendToAngleAndIntake(() -> IntakeConstants.COLLAPSE_POS);
  }

  public Command runRollers() {
    return hold(
        intake,
        "Intake.RunRollers",
        () -> {
          holdExtend();
          intake.runRollers();
        });
  }

  public Command outtakeRollers() {
    return hold(
        intake,
        "Intake.OuttakeRollers",
        () -> {
          holdExtend();
          intake.outtakeRollers();
        });
  }

  public Command stopRollers() {
    return intake
        .run(
            coroutine -> {
              holdExtend();
              intake.stopRollers();
              coroutine.park();
            })
        .named("Intake.StopRollers");
  }

  private Command slowCollapseThen(
      String name, Runnable rollers, Consumer<Coroutine> afterCollapse) {
    return intake
        .run(
            coroutine -> {
              rollers.run();
              if (slowCollapseIntake(coroutine)) {
                afterCollapse.accept(coroutine);
              } else {
                intake.stopExtend();
                warnTimedOut(name);
                coroutine.park();
              }
            })
        .whenCanceled(intake::stopExtend)
        .named(name);
  }

  private void holdCollapsed(Coroutine coroutine) {
    intake.setExtendPosition(IntakeConstants.COLLAPSE_POS);
    coroutine.park();
  }

  public Command slowlyBringIn() {
    return slowCollapseThen("Intake.SlowlyBringIn", intake::runRollers, this::holdCollapsed);
  }

  public Command slowlyBringInWithoutRollers() {
    return slowCollapseThen(
        "Intake.SlowlyBringInWithoutRollers", intake::stopRollers, this::holdCollapsed);
  }

  public Command slowlyBringInThenShake() {
    return slowCollapseThen(
        "Intake.SlowlyBringInThenShake",
        intake::runRollers,
        coroutine ->
            shakeIntakeForever(
                coroutine,
                IntakeConstants.COLLAPSE_POS - IntakeConstants.SHAKE_POS_OFFSET,
                IntakeConstants.SHAKE_POS_OFFSET));
  }

  public Command runExtendVolts(DoubleSupplier volts) {
    return hold(
        intake,
        "Intake.RunExtendVolts",
        () -> {
          intake.stopRollers();
          intake.setExtendVolts(volts.getAsDouble());
        },
        intake::stopExtend);
  }

  public Command stopExtend() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              intake.stopExtend();
              coroutine.park();
            })
        .named("Intake.StopExtend");
  }

  public Command resetExtendPosition() {
    return intake
        .run(
            coroutine -> {
              intake.stopRollers();
              holdExtend();
              intake.resetExtendPosition();
            })
        .named("Intake.ResetExtend");
  }
}
