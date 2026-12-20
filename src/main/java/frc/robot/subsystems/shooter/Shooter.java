package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.MAX_RPM;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.RPM;

import frc.lib.SubsystemBase;
import frc.lib.motors.SparkMaxMotor;
import frc.robot.RobotState;
import java.util.function.Consumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;

/** 4 neo flywheel. */
@Logged
public class Shooter extends SubsystemBase {

  private final SparkMaxMotor flywheel = new SparkMaxMotor(ShooterConstants.motor());
  private final Consumer<Boolean> shooterIsShootingSetter;

  /**
   * @param shooterIsShootingSetter gets told when we're up to speed so the indexer/carpet know to
   *     feed
   */
  public Shooter(Consumer<Boolean> shooterIsShootingSetter) {
    this.shooterIsShootingSetter = shooterIsShootingSetter;
    flywheel.retuneOn(ShooterConstants.class, ShooterConstants::motor);
  }

  /** Shooter regression, distance to hub -> RPM. */
  public static AngularVelocity calculateSetpoint(Distance distance) {
    double meters = distance.in(Meters);
    AngularVelocity velocity = RPM.of(25.30184 * meters * meters - 47.12642 * meters + 1001.70713);
    return velocity.gt(MAX_RPM) ? MAX_RPM : velocity;
  }

  @Logged(name = "At Speed")
  public boolean atSpeed() {
    return flywheel.atSetpoint();
  }

  public Command stop() {
    return runRepeatedly(flywheel::stop).named("Shooter Idle");
  }

  /** Spins up to whatever RobotState wants, finishes once we're at speed. */
  public Command spinUp() {
    return run(
            coro -> {
              do {
                flywheel.setVelocity(RobotState.getShooterSetpoint());
                coro.yield();
              } while (!atSpeed());
            })
        .named("Shooter Spin Up");
  }

  /** Holds speed while shooting, finishes if we drop out of tolerance. */
  public Command shoot() {
    return run(
            coro -> {
              while (atSpeed()) {
                flywheel.setVelocity(RobotState.getShooterSetpoint());
                coro.yield();
              }
            })
        .named("Shooter Shoot");
  }

  public StateMachine stateMachine() {
    StateMachine machine = new StateMachine("Shooter");

    var idle = machine.addState(stop());
    var spinningUp = machine.addState(spinUp());
    var shooting = machine.addState(shoot());

    idle.switchTo(spinningUp).when(RobotState::isShoot);

    spinningUp.switchTo(idle).when(() -> !RobotState.isShoot());
    spinningUp.switchTo(shooting).whenComplete();

    shooting.switchTo(idle).when(() -> !RobotState.isShoot());
    shooting.switchTo(spinningUp).whenComplete();

    shooting.onEnter(() -> shooterIsShootingSetter.accept(true));
    shooting.onExit(() -> shooterIsShootingSetter.accept(false));

    machine.setInitialState(idle);
    return machine;
  }
}
