package frc.robot.subsystems;

import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.motorcontrol.Spark;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Constants.ShooterConstants;

public class ShooterSubsystem extends SubsystemBase {

    private final SparkMax shooterMotor1;
    private final SparkMax shooterMotor2;
    private final SparkMax frontFeeder;
    private final SparkMax backFeeder;

    // private final SparkClosedLoopController shooter1PID;
    // private final SparkClosedLoopController shooter2PID;

    // private final RelativeEncoder shooter1Encoder;
    // private final RelativeEncoder shooter2Encoder;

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
        
    }

    public void runShooter1() {
        shooterMotor1.set(-ShooterConstants.shooterPower);
    }

    public void runShooter2() {
        shooterMotor2.set(ShooterConstants.shooterPower);
    }

    public void runShooters() {
        shooterMotor1.set(-ShooterConstants.shooterPower);
        shooterMotor2.set(ShooterConstants.shooterPower);
    }

    public void runFeeders() {
        backFeeder.set(ShooterConstants.feederPower);
        frontFeeder.set(-ShooterConstants.feederPower);
    }

    public void reverseFeeders() {
         backFeeder.set(-ShooterConstants.feederPower * 1.5);
        frontFeeder.set(ShooterConstants.feederPower * 1.5);
        
    }

    public void stopShooter() {
        shooterMotor1.set(0);
        shooterMotor2.set(0);
    }

    public void stopFeeders() {
        backFeeder.set(0);
        frontFeeder.set(0);
    }
}

