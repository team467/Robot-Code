package first.robot.commands;

import first.robot.mechanisms.floor.Floor;
import first.robot.mechanisms.intake.Intake;
import first.robot.mechanisms.rollers.Rollers;
import first.robot.mechanisms.shooter.Shooter;
import first.robot.mechanisms.swerve.Drive;
import first.robot.mechanisms.swerve.DriveCommands;
import first.robot.mechanisms.tank.Tank;

public class CommandFactory {
  public final DriveCommands drive;
  public final Tank.Commands tank;
  public final Intake.Commands intake;
  public final Rollers.Commands rollers;
  public final Floor.Commands floor;
  public final Shooter.Commands shooter;

  public CommandFactory(
      Drive drive, Tank tank, Intake intake, Rollers rollers, Floor floor, Shooter shooter) {
    this.shooter = new Shooter.Commands(shooter);
    this.drive = new DriveCommands(drive);
    this.tank = new Tank.Commands(tank);
    this.intake = new Intake.Commands(intake);
    this.rollers = new Rollers.Commands(rollers);
    this.floor = new Floor.Commands(floor);
  }
}
