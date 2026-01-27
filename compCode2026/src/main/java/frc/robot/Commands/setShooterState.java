package frc.robot.Commands;

import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ShooterConstants.FeederState;
import frc.robot.Constants.ShooterConstants.ShooterState;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;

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
        if(Math.abs(m_shooter.getShooter2RPM() - targetShooterState.speedRpm) < ShooterConstants.shooterAllowedErr) {
            m_shooter.runFeeders();
        }
        
    }
}
