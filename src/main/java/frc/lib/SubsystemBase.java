package frc.lib;

import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

/** A mechanism that also gets a periodic() every loop. */
public abstract class SubsystemBase implements Mechanism {

  protected SubsystemBase() {
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  protected void periodic() {}
}
