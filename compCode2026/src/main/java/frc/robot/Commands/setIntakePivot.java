package frc.robot.Commands;

import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.IntakeSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class setIntakePivot extends Command {
    private final IntakeSubsystem m_intake;
    private final IntakeConstants.PivotState targetPivotState;

    public setIntakePivot(IntakeSubsystem m_intake, IntakeConstants.PivotState targetPivotState) {
        this.m_intake = m_intake;
        this.targetPivotState = targetPivotState;
        addRequirements(m_intake);
    }

    @Override
    public void initialize() {
        m_intake.setPivotState(targetPivotState);
    }

    @Override
    public boolean isFinished() {
        return true;
    }
}

  
