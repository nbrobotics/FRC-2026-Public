package frc.robot.Commands;

import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.Constants.ShooterConstants;
import edu.wpi.first.wpilibj2.command.InstantCommand;

public class setShooterState extends InstantCommand {
    private final ShooterSubsystem m_shooter;
    private final ShooterConstants.ShooterState targetShooterState;
    private final ShooterConstants.FeederState targetFeederState;

    public setShooterState(ShooterSubsystem m_shooter, ShooterConstants.ShooterState targetShooterState, ShooterConstants.FeederState targetFeederState) {
        this.m_shooter = m_shooter;
        this.targetShooterState = targetShooterState;
        this.targetFeederState = targetFeederState;
        addRequirements(m_shooter);
    }

    @Override
    public void initialize() {
        m_shooter.setShooterState(targetShooterState);
        m_shooter.setFeederState(targetFeederState);
    }
    
}
