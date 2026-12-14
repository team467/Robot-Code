package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.mechanisms.framework.StateComponent;
import first.robot.mechanisms.tank.Tank;
import first.robot.mechanisms.tank.TankConstants;
import first.robot.mechanisms.tank.TankIO;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;

class TankTest {
  private static class RecordingIO extends TankIO.Sim {
    double leftVolts;
    double rightVolts;

    @Override
    public void applyOutputs(TankIO.TankRequest request) {
      leftVolts = request.leftVolts();
      rightVolts = request.rightVolts();
      super.applyOutputs(request);
    }
  }

  private static final RecordingIO io = new RecordingIO();
  private static Scheduler scheduler;
  private static Tank tank;

  @BeforeAll
  static void setUp() {
    HAL.initialize();
    scheduler = Scheduler.getDefault();
    tank = new Tank(io);
    tank.setDefaultCommand(new Tank.Commands(tank).idle());
  }

  @BeforeEach
  void reset() {
    setEnabled(true);
    scheduler.cancelAll();
    loop(2);
    tank.setPose(Pose2d.ZERO);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private static void loop(int times) {
    for (int i = 0; i < times; i++) {
      scheduler.run();
      StateComponent.applyAllOutputs();
    }
  }

  private static void drive(double forward, double turn, int loops) {
    scheduler.schedule(
        tank.run(
                coroutine -> {
                  while (true) {
                    tank.arcade(forward, turn);
                    coroutine.yield();
                  }
                })
            .named("Test.Arcade"));
    loop(loops);
  }

  @Test
  void forwardDrivesBothSidesEquallyAndMovesThePoseAhead() {
    drive(0.5, 0.0, 50);
    assertEquals(0.5 * TankConstants.MAX_VOLTS, io.leftVolts, 1e-9);
    assertEquals(io.leftVolts, io.rightVolts, 1e-9);
    assertTrue(tank.getPose().getX() > 0.5, "moved forward: " + tank.getPose());
    assertEquals(0.0, tank.getPose().getY(), 1e-6);
  }

  @Test
  void positiveTurnRotatesCounterClockwise() {
    drive(0.0, 0.5, 10);
    assertTrue(io.rightVolts > 0.0 && io.leftVolts < 0.0);
    assertTrue(tank.getPose().getRotation().getRadians() > 0.0);
  }

  @Test
  void outputNeverExceedsMaxVolts() {
    drive(1.0, 1.0, 2);
    assertEquals(TankConstants.MAX_VOLTS, io.rightVolts, 1e-9);
    assertEquals(0.0, io.leftVolts, 1e-9);
  }

  @Test
  void disablingStopsTheDrivetrain() {
    drive(1.0, 0.0, 5);
    setEnabled(false);
    loop(2);
    assertEquals(0.0, io.leftVolts, 1e-9);
    assertEquals(0.0, io.rightVolts, 1e-9);
  }
}
