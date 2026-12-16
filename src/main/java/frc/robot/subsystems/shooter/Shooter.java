package frc.robot.subsystems.shooter;

import org.wpilib.command3.StateMachine;
import org.wpilib.epilogue.Logged;

@Logged
public interface Shooter {

  StateMachine stateMachine();

}
