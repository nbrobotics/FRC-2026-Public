package frc.robot.Commands;

import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterSubsystem;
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
        if (m_shooter.shooterAtSpeed()) {
            m_shooter.setShooterState(targetShooterState);
            m_shooter.setFeederState(targetFeederState);
        }
    }

    @Override
    public void end(boolean interrupted) {
        m_shooter.stopFeeders();
        m_shooter.stopShooter();
    }
    
}
