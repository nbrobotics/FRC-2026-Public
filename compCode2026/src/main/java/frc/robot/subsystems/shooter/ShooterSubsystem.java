package frc.robot.subsystems.shooter;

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
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.ShooterConstants.ShooterState;

public class ShooterSubsystem extends SubsystemBase {

    private final SparkMax shooterMotor1;
    private final SparkMax shooterMotor2;
    private final SparkMax frontFeeder;
    private final SparkMax backFeeder;

    private final SparkClosedLoopController shooter1PID;
    private final SparkClosedLoopController shooter2PID;
    private final SparkClosedLoopController backFeederPID;
    private final SparkClosedLoopController frontFeederPID;

    private final RelativeEncoder shooter1Encoder;
    private final RelativeEncoder shooter2Encoder;
    private final RelativeEncoder backFeederEncoder;
    private final RelativeEncoder frontFeederEncoder;

    private ShooterState currentState1 = ShooterState.LONG_SHOT; // default
    private ShooterConstants.FeederState currentState2;

    
    @SuppressWarnings("removal")
    public ShooterSubsystem() {
        shooterMotor1 = new SparkMax(ShooterConstants.kShooter1CanID, MotorType.kBrushless);
        shooterMotor2 = new SparkMax(ShooterConstants.kShooter2CanID, MotorType.kBrushless);
        backFeeder = new SparkMax(ShooterConstants.kBackFeederCanID, MotorType.kBrushless);
        frontFeeder = new SparkMax(ShooterConstants.kFrontFeederCanID, MotorType.kBrushless);
        
        shooterMotor1.configure(Configs.shooterSubsystem.shooter1Config, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        shooterMotor2.configure(Configs.shooterSubsystem.shooter2Config, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        backFeeder.configure(Configs.shooterSubsystem.backFeederConfig, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        frontFeeder.configure(Configs.shooterSubsystem.frontFeederConfig, ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        shooter1PID = shooterMotor1.getClosedLoopController();
        shooter1Encoder = shooterMotor1.getEncoder();
        shooter2PID = shooterMotor2.getClosedLoopController();
        shooter2Encoder = shooterMotor2.getEncoder();
        backFeederPID = backFeeder.getClosedLoopController();
        backFeederEncoder = backFeeder.getEncoder();
        frontFeederPID = frontFeeder.getClosedLoopController();
        frontFeederEncoder = frontFeeder.getEncoder();

    }
    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        SmartDashboard.putNumber("Shooter 1 RPM", getShooter1RPM());
        SmartDashboard.putNumber("Shooter 2 RPM", getShooter2RPM());
        // SmartDashboard.putData("Shooter State", currentState1);
        // SmartDashboard.putString("Feeder State", currentState2.name());
    }

    public void setShooterState(ShooterConstants.ShooterState shooterState) {
        currentState1 = shooterState;

        double targetRPM = shooterState.speedRpm;

        shooter1PID.setSetpoint(-targetRPM, SparkMax.ControlType.kMAXMotionVelocityControl);
        shooter2PID.setSetpoint(targetRPM, SparkMax.ControlType.kMAXMotionVelocityControl);
    }

    public void setDesiredState(ShooterState state) {
        currentState1 = state;
}

    public void setFeederState(ShooterConstants.FeederState feederState) {
        currentState2 = feederState;

        double targetRPM = feederState.speedRpm;

        frontFeederPID.setSetpoint(-targetRPM, SparkMax.ControlType.kMAXMotionVelocityControl);
        backFeederPID.setSetpoint(targetRPM, SparkMax.ControlType.kMAXMotionVelocityControl);
    }

    public void setVisionRPM(double rpm) {
        ShooterState.VISION.setRPM(MathUtil.clamp(rpm, 0, ShooterConstants.shooterMaxVelo));
    }

    public ShooterConstants.ShooterState getCurrentShooterState() {
        return currentState1;
    }

    public ShooterConstants.FeederState getCurrentFeederState() {
        return currentState2;
    }

    public double getShooter1RPM() {
        return shooter1Encoder.getVelocity();
    }

    public double getShooter2RPM() {
        return shooter2Encoder.getVelocity();
    }

    public boolean shooterAtSpeed(double speed) {
       double error2 = Math.abs(getShooter2RPM() - speed);
        return error2 < ShooterConstants.shooterAllowedErr;

    }

    public void resetEncoders() {
        shooter1Encoder.setPosition(0);
        shooter2Encoder.setPosition(0);
        backFeederEncoder.setPosition(0);
        frontFeederEncoder.setPosition(0);
    }

    public void runShooter1() {
        shooterMotor1.set(-0.55);
    }

    public void runShooter2() {
        shooterMotor2.set(ShooterConstants.shooterPower);
    }

    public void runShooters() {
        shooterMotor1.set(-ShooterConstants.shooterPower);
        shooterMotor2.set(ShooterConstants.shooterPower);
    }

    public void setRPM(double rpm) {
        shooter1PID.setSetpoint(-rpm, SparkMax.ControlType.kMAXMotionVelocityControl);
        shooter2PID.setSetpoint(rpm, SparkMax.ControlType.kMAXMotionVelocityControl);
    }

    public void runFeeders() {
        backFeeder.set(ShooterConstants.feederPower * 1.5);
        frontFeeder.set(-0.55);
    }

    public void unjamFeeders() {
        backFeeder.set(0.45);
        frontFeeder.set(0.65);
    }

    public void reverseFeeders() {
        backFeeder.set(ShooterConstants.feederPower * 1.5);
        frontFeeder.set(ShooterConstants.feederPower * 1.5);

    }

    public void outtake() {
        frontFeeder.set(0.15);
    }

    public void autoShoot(double rpm) {
        shooter1PID.setSetpoint(-rpm, SparkMax.ControlType.kMAXMotionVelocityControl);
        shooter2PID.setSetpoint(rpm, SparkMax.ControlType.kMAXMotionVelocityControl);
        backFeeder.set(ShooterConstants.feederPower * 1.5);
        frontFeeder.set(-0.55);
    }

    public void reverseShooter() {
        shooterMotor1.set(0.45);
        shooterMotor2.set(-0.45);
    }


    public void stopShooter() {
        shooter1PID.setSetpoint(-0, SparkMax.ControlType.kMAXMotionVelocityControl);
        shooter2PID.setSetpoint(0, SparkMax.ControlType.kMAXMotionVelocityControl);
    }

    public void stopFeeders() {
        backFeeder.set(0);
        frontFeeder.set(0);
    }
}
