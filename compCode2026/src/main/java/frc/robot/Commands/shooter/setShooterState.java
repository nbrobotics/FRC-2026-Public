package frc.robot.Commands.shooter;

import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.Timer;

public class setShooterState extends Command {
    private final ShooterSubsystem m_shooter;
    private final IntakeSubsystem m_intake;
    private final ShooterConstants.ShooterState targetShooterState;

    private final Timer spinupTimer = new Timer();
    private boolean hasReachedSpeed = false;

    public setShooterState(ShooterSubsystem m_shooter, IntakeSubsystem m_intake, ShooterConstants.ShooterState targetShooterState) {
        this.m_shooter = m_shooter;
        this.m_intake = m_intake;
        this.targetShooterState = targetShooterState;
        addRequirements(m_shooter);
    }

    @Override
    public void initialize() {
        m_shooter.setShooterState(targetShooterState);

        spinupTimer.stop();
        spinupTimer.reset();
        hasReachedSpeed = false;
    }

    @Override
    public void execute() {

        // Detect FIRST time we hit speed
        if (!hasReachedSpeed && m_shooter.shooterAtSpeed(targetShooterState.speedRpm)) {
            hasReachedSpeed = true;
            spinupTimer.start();
        }

        // After 1 second at speed → run feeders
        if (hasReachedSpeed && spinupTimer.get() >= 1.75) {
            m_shooter.runFeeders();
            m_intake.runIntake();
        }
    }

    @Override
    public void end(boolean interrupted) {
        spinupTimer.stop();
        m_shooter.stopShooter();
        m_intake.stopIntake();
    }
}

