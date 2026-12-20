package frc.lib.motors;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;

import java.util.ArrayList;
import java.util.List;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;

/**
 * Everything needed to set up a {@link SparkMaxMotor} or {@link TalonFXMotor}.
 *
 * <p>Positions and velocities going in and out of the motor classes are always in mechanism units
 * (after the gear ratio). PID/FF gains are passed straight to the motor controller though, so they
 * are in that controller's native units:
 *
 * <ul>
 *   <li>SparkMax: per motor rotation (position) / per motor RPM (velocity)
 *   <li>TalonFX: per mechanism rotation / per mechanism rotation per second (phoenix applies the
 *       gear ratio for us)
 * </ul>
 *
 * <pre>{@code
 * new MotorConfig("Rollers", Schematic.intakeMotorCanId)
 *     .currentLimit(Amps.of(45))
 *     .gearRatio(3.0)
 *     .brake(false);
 * }</pre>
 */
public class MotorConfig {

  /** A motor that just copies the leader. */
  public record Follower(int id, boolean opposed) {}

  public final String name;
  public final int id;

  public CANPort canPort = CANPort.CAN_D0;
  public boolean inverted = false;
  public boolean brake = false;
  public Current currentLimit = Amps.of(40);

  /** Motor rotations per mechanism rotation, so a 5:1 reduction is 5. */
  public double gearRatio = 1.0;

  public double kP = 0.0;
  public double kI = 0.0;
  public double kD = 0.0;
  public double kS = 0.0;
  public double kV = 0.0;
  public double kA = 0.0;
  public double kG = 0.0;

  public Angle positionTolerance = Rotations.of(0.02);
  public AngularVelocity velocityTolerance = RPM.of(50);

  public final List<Follower> followers = new ArrayList<>();

  /** Moment of inertia of the mechanism for sim, kg*m^2. */
  public double simMoi = 0.001;

  public MotorConfig(String name, int id) {
    this.name = name;
    this.id = id;
  }

  public MotorConfig canPort(CANPort canPort) {
    this.canPort = canPort;
    return this;
  }

  public MotorConfig inverted(boolean inverted) {
    this.inverted = inverted;
    return this;
  }

  public MotorConfig brake(boolean brake) {
    this.brake = brake;
    return this;
  }

  public MotorConfig currentLimit(Current currentLimit) {
    this.currentLimit = currentLimit;
    return this;
  }

  public MotorConfig gearRatio(double gearRatio) {
    this.gearRatio = gearRatio;
    return this;
  }

  public MotorConfig pid(double kP, double kI, double kD) {
    this.kP = kP;
    this.kI = kI;
    this.kD = kD;
    return this;
  }

  public MotorConfig feedforward(double kS, double kV, double kA) {
    this.kS = kS;
    this.kV = kV;
    this.kA = kA;
    return this;
  }

  public MotorConfig kG(double kG) {
    this.kG = kG;
    return this;
  }

  public MotorConfig positionTolerance(Angle tolerance) {
    this.positionTolerance = tolerance;
    return this;
  }

  public MotorConfig velocityTolerance(AngularVelocity tolerance) {
    this.velocityTolerance = tolerance;
    return this;
  }

  public MotorConfig follower(int id, boolean opposed) {
    followers.add(new Follower(id, opposed));
    return this;
  }

  public MotorConfig simMoi(double simMoi) {
    this.simMoi = simMoi;
    return this;
  }

  /** Copies over everything that is safe to change while running (not ids/followers/ratio). */
  public void copyTunables(MotorConfig other) {
    inverted = other.inverted;
    brake = other.brake;
    currentLimit = other.currentLimit;
    kP = other.kP;
    kI = other.kI;
    kD = other.kD;
    kS = other.kS;
    kV = other.kV;
    kA = other.kA;
    kG = other.kG;
    positionTolerance = other.positionTolerance;
    velocityTolerance = other.velocityTolerance;
  }
}
