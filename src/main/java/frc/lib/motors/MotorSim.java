package frc.lib.motors;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.simulation.RoboRioSim;

/** Super basic physics for one motor (+ its followers) spinning an inertia. Good enough for sim. */
class MotorSim {

  static final double DT = 0.02;

  private final DCMotorSim sim;

  MotorSim(DCMotor gearbox, MotorConfig config) {
    sim =
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(gearbox, config.simMoi, config.gearRatio),
            gearbox);
  }

  void update(double volts) {
    sim.setInputVoltage(volts);
    sim.update(DT);
    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(Math.abs(sim.getCurrentDraw())));
  }

  /** Mechanism position, rotations. */
  double positionRotations() {
    return sim.getAngularPosition() / (2 * Math.PI);
  }

  /** Mechanism velocity, rotations per second. */
  double velocityRps() {
    return sim.getAngularVelocity() / (2 * Math.PI);
  }

  double currentAmps() {
    return Math.abs(sim.getCurrentDraw());
  }

  void setPositionRotations(double rotations) {
    sim.setAngle(rotations * 2 * Math.PI);
  }
}
