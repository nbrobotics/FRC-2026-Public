package frc.robot.Commands.shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class shootAndIntake extends Command {
    private final ShooterSubsystem m_shooter;

    public shootAndIntake(ShooterSubsystem m_shooter) {
        this.m_shooter = m_shooter;
        addRequirements(m_shooter);
    }

    @Override
    public void initialize() {
        m_shooter.runShooters();
        m_shooter.runFeeders();
    }

    @Override
    public void end(boolean interrupted) {
        m_shooter.stopFeeders();
        m_shooter.stopShooter();
    }

}
