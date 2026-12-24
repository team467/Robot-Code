package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

@Teleop
public class TestMode implements OpMode {

  Robot r;

  public TestMode(Robot r) {
    this.r = r;
  }

  @Override
  public void start() {
    OpMode.super.start();

    Scheduler.getDefault().schedule(r.index());
  }
}
