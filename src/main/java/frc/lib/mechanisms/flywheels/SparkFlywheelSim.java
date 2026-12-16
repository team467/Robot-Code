package frc.lib.mechanisms.flywheels;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.SparkMax;
import org.wpilib.command3.Scheduler;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.RoboRioSim;

@Logged
public class SparkFlywheelSim {

  private FlywheelSim flywheelSim;
  private SparkMaxSim sim;

  public SparkFlywheelSim(SparkMax leader, double j, double gearRatio, int numMotors) {
    DCMotor motors = DCMotor.getNEO(numMotors);
    flywheelSim =
        new FlywheelSim(Models.flywheelFromPhysicalConstants(motors, j, gearRatio), motors);
    sim = new SparkMaxSim(leader, DCMotor.getNEO(1));
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public void periodic() {
    double voltage = sim.getBusVoltage() * sim.getAppliedOutput();

    flywheelSim.setInputVoltage(voltage);

    flywheelSim.update(0.02);

    sim.iterate(
        RadiansPerSecond.of(flywheelSim.getAngularVelocity()).in(RPM),
        RoboRioSim.getVInVoltage(),
        0.02);

    RoboRioSim.setVInVoltage(
        BatterySim.calculateDefaultBatteryLoadedVoltage(
            Math.max(0.0, flywheelSim.getCurrentDraw())));
  }
}
