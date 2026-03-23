package frc.robot.Commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.IntakeConstants.PivotState;
import frc.robot.subsystems.IntakeSubsystem;

public class oscillateIntake extends Command {

    private final IntakeSubsystem intake;
    private final PivotState stateA;
    private final PivotState stateB;
    private final double intervalSeconds;

    private final Timer timer = new Timer();
    private boolean onStateA = true;

    /**
     * Oscillates the intake pivot between two PivotStates while running the intake
     * wheels. Designed to be bound to a trigger with whileTrue().
     *
     * @param intake          The IntakeSubsystem instance.
     * @param stateA          The first pivot state (starts here).
     * @param stateB          The second pivot state.
     * @param intervalSeconds How long to hold each state before switching.
     */
    public oscillateIntake(IntakeSubsystem intake, PivotState stateA, PivotState stateB,
            double intervalSeconds) {
        this.intake = intake;
        this.stateA = stateA;
        this.stateB = stateB;
        this.intervalSeconds = intervalSeconds;
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        timer.restart();
        onStateA = true;
        intake.setPivotState(stateA);
        intake.runIntake();
    }

    @Override
    public void execute() {
        if (timer.hasElapsed(intervalSeconds)) {
            onStateA = !onStateA;
            intake.setPivotState(onStateA ? stateA : stateB);
            timer.restart();
        }
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopIntake();
        intake.setPivotState(PivotState.INTAKE_DOWN); // snap pivot motor to 0 output via closed loop            // hard stop — remove if you want closed-loop hold
    }

    @Override
    public boolean isFinished() {
        return false; // runs until the trigger is released
    }
}