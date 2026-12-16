package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.TalonFX;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;

@Logged
public class KrakenSim {

  private FlywheelSim flywheelSim;
  private TalonFX kraken;

  public KrakenSim(TalonFX kraken, double j, double gearRatio, int numMotors) {
    this.kraken = kraken;
    DCMotor motors = DCMotor.getKrakenX44(numMotors);
    flywheelSim =
        new FlywheelSim(Models.flywheelFromPhysicalConstants(motors, j, gearRatio), motors);

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    var sim = kraken.getSimState();

    double voltage = sim.getMotorVoltage();

    flywheelSim.setInputVoltage(voltage);

    flywheelSim.update(0.02);

    sim.setRotorVelocity(RadiansPerSecond.of(flywheelSim.getAngularVelocity()).in(RPM));
    sim.setRotorAcceleration(
        RadiansPerSecond.of(flywheelSim.getAngularVelocity()).times(0.02).in(RPM));

    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(
            Math.max(0.0, flywheelSim.getCurrentDraw())));

    sim.setSupplyVoltage(RoboRioSim.getVInVoltage());
  }
}
