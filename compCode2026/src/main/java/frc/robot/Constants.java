// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static final class DriveConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kMaxSpeedMetersPerSecond = 1;
    public static final double kMaxAngularSpeed = 0.35 * Math.PI; // radians per second

    public static final double STANDOFF_METERS = 1.65; // Desired distance from AprilTag when pathfinding to vision

     public static final double kDirectionSlewRate = 1.0; // radians per second
    public static final double kMagnitudeSlewRate = 1.0; // percent per second (1 = 100%)
    public static final double kRotationalSlewRate = 1.5; // percent per second (1 = 100%)

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(26.5);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(26.5);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics = new SwerveDriveKinematics(
        new Translation2d(kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
        new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN IDs
    public static final int kFrontLeftDrivingCanId = 8;
    public static final int kRearLeftDrivingCanId = 6;
    public static final int kFrontRightDrivingCanId = 2;
    public static final int kRearRightDrivingCanId = 4;

    public static final int kFrontLeftTurningCanId = 7;
    public static final int kRearLeftTurningCanId = 5;
    public static final int kFrontRightTurningCanId = 1;
    public static final int kRearRightTurningCanId = 3;

    public static final boolean kGyroReversed = true;

    public static class PathPlannerConstants {
      public static final PathConstraints pathConstraints = new PathConstraints(0.5, 1, Units.degreesToRadians(360),
          Units.degreesToRadians(360));
      public static final PathConstraints netConstraints = new PathConstraints(3, 4, Units.degreesToRadians(360),
          Units.degreesToRadians(360));
      public static final double pathGenerationToleranceMeters = 0.011; // Technically it's anything larger than 0.01,
                                                                        // but I'm adding .001 just to be safe
      public static final double LEDpathToleranceMeters = 0.03;

    }
  }

  public static final class ShooterConstants {

    public static final int kShooter1CanID = 11;
    public static final int kShooter2CanID = 12;
    public static final int kBackFeederCanID = 13;
    public static final int kFrontFeederCanID = 14;

    public static final double shooterP = 0.000466;
    public static final double shooterI = 0.00000125;
    public static final double shooterD = 0.000025;
    public static final double shooterFF = 5.2;

    public static final double feederP = 0.0002;
    public static final double feederI = 0.00;
    public static final double feederD = 0.00;
    public static final double feederFF = 1.5;

    public static final double shooterMaxVelo = 6150;
    public static final double shooterMaxAccel = 3000;
    public static final double shooterAllowedErr = 50;
    public static final double ballExitVelo = 8.0;

    public static final double feederMaxVelo = 3000;
    public static final double feederMaxAccel = 500;
    public static final double feederAllowedErr = 400;

    public static final double shooterPower = 0.75;
    public static final double feederPower = 0.5;

    public static final double IDLE = 0.0;
    public static final double PASSING = 2000;
    public static final double SHORT_SHOT = 3000;
    public static final double LONG_SHOT = 3250;

    // TODO: Add hood angles later if needed
    public enum ShooterState {
      PASSING(ShooterConstants.PASSING),
      SHORT_SHOT(ShooterConstants.SHORT_SHOT),
      LONG_SHOT(ShooterConstants.LONG_SHOT),
      VISION(0.0),
      IDLE(ShooterConstants.IDLE);

      public double speedRpm;

      ShooterState(double speedRpm) {
        this.speedRpm = speedRpm;
      }

      public double getSpeedRpm() {
        return speedRpm;
      }

      public void setRPM(double rpm) {
        this.speedRpm = rpm;
      }
    }

    public static final double FEEDING = 1000;
    public static final double REVERSING = -1000;
    public static final double IDLEFEED = 0.0;

    public enum FeederState {
      FEEDING(ShooterConstants.FEEDING),
      REVERSING(ShooterConstants.REVERSING),
      IDLE(ShooterConstants.IDLEFEED);

      public final double speedRpm;

      private FeederState(double speedRpm) {
        this.speedRpm = speedRpm;
      }
    }

  }

  public static final class IntakeConstants {
    public static final int kIntakeCanID = 15;
    public static final int kPivotCanID = 16;

    public static final double pivotP = 3;
    public static final double pivotI = 0.0;
    public static final double pivotD = 0.05;
    public static final double pivotFF = 0.25;

    public static final double intakePower = -0.75;

    public static final double pivotMaxVelo = 1000; // degrees per second
    public static final double pivotMaxAccel = 400; // degrees per second squared
    public static final double pivotAllowedErr = 0.02; // degrees

    public static final double INTAKE_DOWN = 31;
    public static final double INTAKE_UP = 1.2;
    public static final double OSCILLATE1 = 20.0;
    

    public enum PivotState {
      INTAKE_DOWN(IntakeConstants.INTAKE_DOWN),
      INTAKE_UP(IntakeConstants.INTAKE_UP),
      OSCILLATE1(IntakeConstants.OSCILLATE1);

      public final double setpoint;

      private PivotState(double setpoint) {
        this.setpoint = setpoint;
      }
    }

  }

  public static boolean disableHAL = false;

  public static void disableHAL() {
    disableHAL = true;
  }

  public static final class ModuleConstants {
    // The MAXSwerve module can be configured with one of three pinion gears: 12T,
    // 13T, or 14T. This changes the drive speed of the module (a pinion gear with
    // more teeth will result in a robot that drives faster).
    public static final int kDrivingMotorPinionTeeth = 14;

    // Calculations required for driving motor conversion factors and feed forward
    public static final double kDrivingMotorFreeSpeedRps = NeoMotorConstants.kFreeSpeedRpm / 60;
    public static final double kWheelDiameterMeters = 0.0762;
    public static final double kWheelCircumferenceMeters = kWheelDiameterMeters * Math.PI;
    // 45 teeth on the wheel's bevel gear, 22 teeth on the first-stage spur gear, 15
    // teeth on the bevel pinion
    public static final double kDrivingMotorReduction = (45.0 * 22) / (kDrivingMotorPinionTeeth * 15);
    public static final double kDriveWheelFreeSpeedRps = (kDrivingMotorFreeSpeedRps * kWheelCircumferenceMeters)
        / kDrivingMotorReduction;
  }

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;
    public static final double kDriveDeadband = 0.05;
  }

  public static final class AutoConstants {
    public static final double kMaxSpeedMetersPerSecond = 3;
    public static final double kMaxAccelerationMetersPerSecondSquared = 3;
    public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
    public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;

    public static final double kPXController = 1;
    public static final double kPYController = 1;
    public static final double kPThetaController = 1;

     public static final PIDConstants kTranslationPID = new PIDConstants(1.9, 0.0, 0.065); // Translation PID constants
             
    public static final PIDConstants kRotationPID =  new PIDConstants(0.128, 0.0, 0.05);  // Rotation PID constants

    // Constraint for the motion profiled robot angle controller
    public static final TrapezoidProfile.Constraints kThetaControllerConstraints = new TrapezoidProfile.Constraints(
        kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
  }

  public static final class NeoMotorConstants {
    public static final double kFreeSpeedRpm = 5676;
  }
}
