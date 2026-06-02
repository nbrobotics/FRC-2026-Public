package frc.robot.Commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;

public class intakeBalls extends Command {
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;

    public intakeBalls(IntakeSubsystem intake, ShooterSubsystem shooter) {
        this.intake = intake;
        this.shooter = shooter;
        addRequirements(intake, shooter);
    }

    @Override
    public void initialize() {
        intake.runIntake();
        shooter.outtake();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopIntake();
        shooter.stopFeeders();
    }

    
}
