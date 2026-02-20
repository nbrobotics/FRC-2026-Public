package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import frc.robot.Configs;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.IntakeConstants.PivotState;
import frc.robot.Constants.ShooterConstants;

public class IntakeSubsystem extends SubsystemBase {

    private final SparkMax intakeMotor;
    private final SparkMax pivotMotor;

    private final SparkClosedLoopController pivotPID;
    private final RelativeEncoder pivotEncoder;
    private PivotState currentState;

    @SuppressWarnings("removal")
    public IntakeSubsystem() {
        intakeMotor = new SparkMax(IntakeConstants.kIntakeCanID, MotorType.kBrushless);
        pivotMotor = new SparkMax(IntakeConstants.kPivotCanID, MotorType.kBrushless);

        intakeMotor.configure(Configs.intakeSubsystem.intakeConfig, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        pivotMotor.configure(Configs.intakeSubsystem.pivotConfig, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        pivotPID = pivotMotor.getClosedLoopController();
        pivotEncoder = pivotMotor.getEncoder();
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Pivot Encoder", pivotEncoder.getPosition());
        // SmartDashboard.putString("Pivot State", currentState.name());

    }

    public void runIntake() {
        intakeMotor.set(IntakeConstants.intakePower);
    }

    public void reverseIntake() {
         intakeMotor.set(-IntakeConstants.intakePower);
    }

    public void stopIntake() {
        intakeMotor.set(0.0);
    }

    public void resetEncoder() {
        pivotEncoder.setPosition(0);
    }

    public void setPivotState(PivotState state) {
        currentState = state;
        double setpoint = state.setpoint;
        pivotPID.setSetpoint(setpoint, SparkMax.ControlType.kMAXMotionPositionControl);
    }
}