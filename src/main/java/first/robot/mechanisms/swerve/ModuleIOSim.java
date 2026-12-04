package first.robot.mechanisms.swerve;

import static first.robot.mechanisms.swerve.DriveConstants.*;

import first.robot.Constants;
import first.robot.util.tunable.TunableWatchdog;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.Timer;

public class ModuleIOSim implements ModuleIO {
  private static final double DRIVE_MOI = 0.025;
  private static final double TURN_MOI = 0.004;
  private static final double MAX_VOLTS = 12.0;

  private final DCMotorSim driveSim;
  private final DCMotorSim turnSim;

  private boolean driveClosedLoop = false;
  private boolean turnClosedLoop = false;
  private final PIDController driveController = new PIDController(DRIVE_SIM_P, 0, DRIVE_SIM_D);
  private final PIDController turnController = new PIDController(TURN_SIM_P, 0, TURN_SIM_D);
  private double driveFFVolts = 0.0;
  private double driveAppliedVolts = 0.0;
  private double turnAppliedVolts = 0.0;

  public ModuleIOSim() {
    driveSim =
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(
                DRIVE_GEARBOX, DRIVE_MOI, DRIVE_MOTOR_REDUCTION),
            DRIVE_GEARBOX);
    turnSim =
        new DCMotorSim(
            Models.singleJointedArmFromPhysicalConstants(
                TURN_GEARBOX, TURN_MOI, TURN_MOTOR_REDUCTION),
            TURN_GEARBOX);

    turnController.enableContinuousInput(-Math.PI, Math.PI);

    TunableWatchdog.watch(
        "Simulated swerve module",
        () -> new double[] {DRIVE_SIM_P, DRIVE_SIM_D, TURN_SIM_P, TURN_SIM_D},
        this::applyGains);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    if (driveClosedLoop) {
      driveAppliedVolts = driveFFVolts + driveController.calculate(driveSim.getAngularVelocity());
    } else {
      driveController.reset();
    }
    if (turnClosedLoop) {
      turnAppliedVolts = turnController.calculate(turnSim.getAngularPosition());
    } else {
      turnController.reset();
    }

    driveSim.setInputVoltage(Math.clamp(driveAppliedVolts, -MAX_VOLTS, MAX_VOLTS));
    turnSim.setInputVoltage(Math.clamp(turnAppliedVolts, -MAX_VOLTS, MAX_VOLTS));
    driveSim.update(Constants.LOOP_PERIOD_SECONDS);
    turnSim.update(Constants.LOOP_PERIOD_SECONDS);

    inputs.driveConnected = true;
    inputs.drivePositionRad = driveSim.getAngularPosition();
    inputs.driveVelocityRadPerSec = driveSim.getAngularVelocity();
    inputs.driveAppliedVolts = driveAppliedVolts;
    inputs.driveCurrentAmps = Math.abs(driveSim.getCurrentDraw());

    inputs.turnConnected = true;
    inputs.turnPosition = new Rotation2d(turnSim.getAngularPosition());
    inputs.turnVelocityRadPerSec = turnSim.getAngularVelocity();
    inputs.turnAppliedVolts = turnAppliedVolts;
    inputs.turnCurrentAmps = Math.abs(turnSim.getCurrentDraw());

    inputs.odometryTimestamps = new double[] {Timer.getMonotonicTimestamp()};
    inputs.odometryDrivePositionsRad = new double[] {inputs.drivePositionRad};
    inputs.odometryTurnPositions = new Rotation2d[] {inputs.turnPosition};
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveClosedLoop = false;
    driveAppliedVolts = output;
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnClosedLoop = false;
    turnAppliedVolts = output;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveClosedLoop = true;
    driveFFVolts = DRIVE_SIM_KS * Math.signum(velocityRadPerSec) + DRIVE_SIM_KV * velocityRadPerSec;
    driveController.setSetpoint(velocityRadPerSec);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    turnClosedLoop = true;
    turnController.setSetpoint(rotation.getRadians());
  }

  private void applyGains() {
    driveController.setPID(DRIVE_SIM_P, 0, DRIVE_SIM_D);
    turnController.setPID(TURN_SIM_P, 0, TURN_SIM_D);
  }
}
