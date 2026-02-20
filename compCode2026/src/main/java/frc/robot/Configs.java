package frc.robot;

import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.ShooterConstants;

public final class Configs {
        public static final class MAXSwerveModule {
                public static final SparkMaxConfig drivingConfig = new SparkMaxConfig();
                public static final SparkMaxConfig turningConfig = new SparkMaxConfig();

                static {
                        // Use module constants to calculate conversion factors and feed forward gain.
                        double drivingFactor = ModuleConstants.kWheelDiameterMeters * Math.PI
                                        / ModuleConstants.kDrivingMotorReduction;
                        double turningFactor = 2 * Math.PI;
                        double nominalVoltage = 12.0;
                        double drivingVelocityFeedForward = nominalVoltage / ModuleConstants.kDriveWheelFreeSpeedRps;

                        drivingConfig
                                        .idleMode(IdleMode.kBrake)
                                        .smartCurrentLimit(50);
                        drivingConfig.encoder
                                        .positionConversionFactor(drivingFactor) // meters
                                        .velocityConversionFactor(drivingFactor / 60.0); // meters per second
                        drivingConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        // These are example gains you may need to them for your own robot!
                                        .pid(0.04, 0, 0)
                                        .outputRange(-1, 1).feedForward.kV(drivingVelocityFeedForward);

                        turningConfig
                                        .idleMode(IdleMode.kBrake)
                                        .smartCurrentLimit(20);

                        turningConfig.absoluteEncoder
                                        // Invert the turning encoder, since the output shaft rotates in the opposite
                                        // direction of the steering motor in the MAXSwerve Module.
                                        .inverted(true)
                                        .positionConversionFactor(turningFactor) // radians
                                        .velocityConversionFactor(turningFactor / 60.0) // radians per second
                                        // This applies to REV Through Bore Encoder V2 (use REV_ThroughBoreEncoder for
                                        // V1):
                                        .apply(AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder);

                        turningConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
                                        // These are example gains you may need to them for your own robot!
                                        .pid(1.05, 0.01, 0)
                                        .outputRange(-1, 1)
                                        // Enable PID wrap around for the turning motor. This will allow the PID
                                        // controller to go through 0 to get to the setpoint i.e. going from 350 degrees
                                        // to 10 degrees will go through 0 rather than the other direction which is a
                                        // longer route.
                                        .positionWrappingEnabled(true)
                                        .positionWrappingInputRange(0, turningFactor);
                }
        }

        public static final class shooterSubsystem {
                public static final SparkMaxConfig shooter1Config = new SparkMaxConfig();
                public static final SparkMaxConfig shooter2Config = new SparkMaxConfig();
                public static final SparkMaxConfig backFeederConfig = new SparkMaxConfig();
                public static final SparkMaxConfig frontFeederConfig = new SparkMaxConfig();

                static {

                        shooter1Config
                                        .idleMode(IdleMode.kCoast)
                                        .smartCurrentLimit(40);

                        shooter1Config.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        .pid(ShooterConstants.shooterP,
                                                        ShooterConstants.shooterI,
                                                        ShooterConstants.shooterD)
                                        .outputRange(-1, 1)

                                        .p(ShooterConstants.shooterP, ClosedLoopSlot.kSlot1)
                                        .i(ShooterConstants.shooterI, ClosedLoopSlot.kSlot1)
                                        .d(ShooterConstants.shooterD, ClosedLoopSlot.kSlot1).feedForward
                                        .kV(ShooterConstants.shooterFF, ClosedLoopSlot.kSlot1);

                        shooter1Config.closedLoop.maxMotion
                                        .cruiseVelocity(ShooterConstants.shooterMaxVelo)
                                        .maxAcceleration(ShooterConstants.shooterMaxAccel)
                                        .allowedProfileError(ShooterConstants.shooterAllowedErr)

                                        .cruiseVelocity(ShooterConstants.shooterMaxVelo, ClosedLoopSlot.kSlot1)
                                        .maxAcceleration(ShooterConstants.shooterMaxAccel, ClosedLoopSlot.kSlot1)
                                        .allowedProfileError(ShooterConstants.shooterAllowedErr, ClosedLoopSlot.kSlot1);

                        shooter2Config
                                        .idleMode(IdleMode.kCoast)
                                        .smartCurrentLimit(40);

                        shooter2Config.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        .pid(ShooterConstants.shooterP,
                                                        ShooterConstants.shooterI,
                                                        ShooterConstants.shooterD)
                                        .outputRange(-1, 1)

                                        .p(ShooterConstants.shooterP, ClosedLoopSlot.kSlot1)
                                        .i(ShooterConstants.shooterI, ClosedLoopSlot.kSlot1)
                                        .d(ShooterConstants.shooterD, ClosedLoopSlot.kSlot1).feedForward
                                        .kV(ShooterConstants.shooterFF, ClosedLoopSlot.kSlot1);

                        shooter2Config.closedLoop.maxMotion
                                        .cruiseVelocity(ShooterConstants.shooterMaxVelo)
                                        .maxAcceleration(ShooterConstants.shooterMaxAccel)
                                        .allowedProfileError(ShooterConstants.shooterAllowedErr)

                                        .cruiseVelocity(ShooterConstants.shooterMaxVelo, ClosedLoopSlot.kSlot1)
                                        .maxAcceleration(ShooterConstants.shooterMaxAccel, ClosedLoopSlot.kSlot1)
                                        .allowedProfileError(ShooterConstants.shooterAllowedErr, ClosedLoopSlot.kSlot1);

                        backFeederConfig
                                        .idleMode(IdleMode.kBrake)
                                        .smartCurrentLimit(30);

                        backFeederConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        .pid(ShooterConstants.feederP,
                                                        ShooterConstants.feederI,
                                                        ShooterConstants.feederD)
                                        .outputRange(-1, 1)

                                        .p(ShooterConstants.feederP, ClosedLoopSlot.kSlot1)
                                        .i(ShooterConstants.feederI, ClosedLoopSlot.kSlot1)
                                        .d(ShooterConstants.feederD, ClosedLoopSlot.kSlot1).feedForward
                                        .kV(ShooterConstants.feederFF, ClosedLoopSlot.kSlot1);

                        backFeederConfig.closedLoop.maxMotion
                                        .cruiseVelocity(ShooterConstants.feederMaxVelo)
                                        .maxAcceleration(ShooterConstants.feederMaxAccel)
                                        .allowedProfileError(ShooterConstants.feederAllowedErr)

                                        .cruiseVelocity(ShooterConstants.feederMaxVelo, ClosedLoopSlot.kSlot1)
                                        .maxAcceleration(ShooterConstants.feederMaxAccel, ClosedLoopSlot.kSlot1)
                                        .allowedProfileError(ShooterConstants.feederAllowedErr, ClosedLoopSlot.kSlot1);

                        frontFeederConfig
                                        .idleMode(IdleMode.kBrake)
                                        .smartCurrentLimit(30);

                        frontFeederConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        .pid(ShooterConstants.feederP,
                                                        ShooterConstants.feederI,
                                                        ShooterConstants.feederD)
                                        .outputRange(-1, 1)

                                        .p(ShooterConstants.feederP, ClosedLoopSlot.kSlot1)
                                        .i(ShooterConstants.feederI, ClosedLoopSlot.kSlot1)
                                        .d(ShooterConstants.feederD, ClosedLoopSlot.kSlot1).feedForward
                                        .kV(ShooterConstants.feederFF, ClosedLoopSlot.kSlot1);

                        frontFeederConfig.closedLoop.maxMotion
                                        .cruiseVelocity(ShooterConstants.feederMaxVelo)
                                        .maxAcceleration(ShooterConstants.feederMaxAccel)
                                        .allowedProfileError(ShooterConstants.feederAllowedErr)

                                        .cruiseVelocity(ShooterConstants.feederMaxVelo, ClosedLoopSlot.kSlot1)
                                        .maxAcceleration(ShooterConstants.feederMaxAccel, ClosedLoopSlot.kSlot1)
                                        .allowedProfileError(ShooterConstants.feederAllowedErr, ClosedLoopSlot.kSlot1);

                }
        }
        public static final class intakeSubsystem {

                public static final SparkMaxConfig intakeConfig = new SparkMaxConfig();
                public static final SparkMaxConfig pivotConfig = new SparkMaxConfig();

                static {

                        intakeConfig
                                        .idleMode(IdleMode.kCoast)
                                        .smartCurrentLimit(30);

                        pivotConfig
                                        .idleMode(IdleMode.kBrake)
                                        .smartCurrentLimit(30);

                        pivotConfig.closedLoop
                                        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                                        .pid(IntakeConstants.pivotP,
                                                        ShooterConstants.shooterI,
                                                        IntakeConstants.pivotD)
                                        .outputRange(-1, 1)

                                        .p(IntakeConstants.pivotP, ClosedLoopSlot.kSlot1)
                                        .i(IntakeConstants.pivotI, ClosedLoopSlot.kSlot1)
                                        .d(IntakeConstants.pivotD, ClosedLoopSlot.kSlot1).feedForward
                                        .kV(IntakeConstants.pivotFF, ClosedLoopSlot.kSlot1);
                        pivotConfig.closedLoop.maxMotion
                                        .cruiseVelocity(IntakeConstants.pivotMaxVelo)
                                        .maxAcceleration(IntakeConstants.pivotMaxAccel)
                                        .allowedProfileError(IntakeConstants.pivotAllowedErr)
                                        .cruiseVelocity(IntakeConstants.pivotMaxVelo, ClosedLoopSlot.kSlot1)
                                        .maxAcceleration(IntakeConstants.pivotMaxAccel, ClosedLoopSlot.kSlot1)
                                        .allowedProfileError(IntakeConstants.pivotAllowedErr, ClosedLoopSlot.kSlot1);

                }


        }

}
