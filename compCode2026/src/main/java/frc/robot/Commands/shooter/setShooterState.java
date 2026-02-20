package frc.robot.Commands.shooter;

import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class setShooterState extends Command {
    private final ShooterSubsystem m_shooter;
    private final ShooterConstants.ShooterState targetShooterState;

    public setShooterState(ShooterSubsystem m_shooter, ShooterConstants.ShooterState targetShooterState) {
        this.m_shooter = m_shooter;
        this.targetShooterState = targetShooterState;
        addRequirements(m_shooter);
    }

    @Override
    public void initialize() {
        m_shooter.setShooterState(targetShooterState);
    }

    @Override
    public void execute() {
        if (m_shooter.shooterAtSpeed(targetShooterState.speedRpm) == true) {
            m_shooter.runFeeders();
        } 
    }
    
    @Override
    public void end(boolean interrupted) {
        m_shooter.stopShooter();
    }
}
