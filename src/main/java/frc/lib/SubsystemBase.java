package frc.lib;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

public class SubsystemBase implements Mechanism {

  protected SubsystemBase() {
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  void periodic() {
  }
}
