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

    public static final int kGyroCanID = 20;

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

  public static final double SHOOT_RANGE_MIN = 1.25;   // meters
  public static final double SHOOT_RANGE_MAX = 1.5;   // meters
  public static final double SHOOT_YAW_TOLERANCE = 4.5; // degrees

    public static final double IDLE = 0.0;
    public static final double PASSING = 2000;
    public static final double SHORT_SHOT = 2750;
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

    public static final double INTAKE_DOWN = 34;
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

  public class BlinkinPatterns {
    public enum BlinkinPattern {
    /*
     * Fixed Palette Pattern
     */
    RAINBOW_RAINBOW_PALETTE(-0.99),
    RAINBOW_PARTY_PALETTE(-0.97),
    RAINBOW_OCEAN_PALETTE(-0.95),
    RAINBOW_LAVA_PALETTE(-0.93),
    RAINBOW_FOREST_PALETTE(-0.91),
    RAINBOW_WITH_GLITTER(-0.89),
    CONFETTI(-0.87),
    SHOT_RED(-0.85),
    SHOT_BLUE(-0.83),
    SHOT_WHITE(-0.81),
    SINELON_RAINBOW_PALETTE(-0.79),
    SINELON_PARTY_PALETTE(-0.77),
    SINELON_OCEAN_PALETTE(-0.75),
    SINELON_LAVA_PALETTE(-0.73),
    SINELON_FOREST_PALETTE(-0.71),
    BEATS_PER_MINUTE_RAINBOW_PALETTE(-0.69),
    BEATS_PER_MINUTE_PARTY_PALETTE(-0.67),
    BEATS_PER_MINUTE_OCEAN_PALETTE(-0.65),
    BEATS_PER_MINUTE_LAVA_PALETTE(-0.63),
    BEATS_PER_MINUTE_FOREST_PALETTE(-0.61),
    FIRE_MEDIUM(-0.59),
    FIRE_LARGE(-0.57),
    TWINKLES_RAINBOW_PALETTE(-0.55),
    TWINKLES_PARTY_PALETTE(-0.53),
    TWINKLES_OCEAN_PALETTE(-0.51),
    TWINKLES_LAVA_PALETTE(-0.49),
    TWINKLES_FOREST_PALETTE(-0.47),
    COLOR_WAVES_RAINBOW_PALETTE(-0.45),
    COLOR_WAVES_PARTY_PALETTE(-0.43),
    COLOR_WAVES_OCEAN_PALETTE(-0.41),
    COLOR_WAVES_LAVA_PALETTE(-0.39),
    COLOR_WAVES_FOREST_PALETTE(-0.37),
    LARSON_SCANNER_RED(-0.35),
    LARSON_SCANNER_GRAY(-0.33),
    LIGHT_CHASE_RED(-0.31),
    LIGHT_CHASE_BLUE(-0.29),
    LIGHT_CHASE_GRAY(-0.27),
    HEARTBEAT_RED(-0.25),
    HEARTBEAT_BLUE(-0.23),
    HEARTBEAT_WHITE(-0.21),
    HEARTBEAT_GRAY(-0.19),
    BREATH_RED(-0.17),
    BREATH_BLUE(-0.15),
    BREATH_GRAY(-0.13),
    STROBE_RED(-0.11),
    STROBE_BLUE(-0.09),
    STROBE_GOLD(-0.07),
    STROBE_WHITE(-0.05),
    /*
     * CP1: Color 1 Pattern
     */
    CP1_END_TO_END_BLEND_TO_BLACK(-0.03),
    CP1_LARSON_SCANNER(-0.01),
    CP1_LIGHT_CHASE(+0.01),
    CP1_HEARTBEAT_SLOW(+0.03),
    CP1_HEARTBEAT_MEDIUM(+0.05),
    CP1_HEARTBEAT_FAST(+0.07),
    CP1_BREATH_SLOW(+0.09),
    CP1_BREATH_FAST(+0.11),
    CP1_SHOT(+0.13),
    CP1_STROBE(+0.15),
    /*
     * CP2: Color 2 Pattern
     */
    CP2_END_TO_END_BLEND_TO_BLACK(+0.17),
    CP2_LARSON_SCANNER(+0.19),
    CP2_LIGHT_CHASE(+0.21),
    CP2_HEARTBEAT_SLOW(+0.23),
    CP2_HEARTBEAT_MEDIUM(+0.25),
    CP2_HEARTBEAT_FAST(+0.27),
    CP2_BREATH_SLOW(+0.29),
    CP2_BREATH_FAST(+0.31),
    CP2_SHOT(+0.33),
    CP2_STROBE(+0.35),
    /*
     * CP1_2: Color 1 and 2 Pattern
     */
    CP1_2_SPARKLE_1_ON_2(+0.37),
    CP1_2_SPARKLE_2_ON_1(+0.39),
    CP1_2_COLOR_GRADIENT(+0.41),
    CP1_2_BEATS_PER_MINUTE(+0.43),
    CP1_2_END_TO_END_BLEND_1_TO_2(+0.45),
    CP1_2_END_TO_END_BLEND(+0.47),
    CP1_2_NO_BLENDING(+0.49),
    CP1_2_TWINKLES(+0.51),
    CP1_2_COLOR_WAVES(+0.53),
    CP1_2_SINELON(+0.55),
    /*
     * Solid color
     */
    HOT_PINK(+0.57),
    DARK_RED(+0.59),
    RED(+0.61),
    RED_ORANGE(+0.63),
    ORANGE(+0.65),
    GOLD(+0.67),
    YELLOW(+0.69),
    LAWN_GREEN(+0.71),
    LIME(+0.73),
    DARK_GREEN(+0.75),
    GREEN(+0.77),
    BLUE_GREEN(+0.79),
    AQUA(+0.81),
    SKY_BLUE(+0.83),
    DARK_BLUE(+0.85),
    BLUE(+0.87),
    BLUE_VIOLET(+0.89),
    VIOLET(+0.91),
    WHITE(+0.93),
    GRAY(+0.95),
    DARK_GRAY(+0.97),
    BLACK(+0.99);

    public final double value;
    private BlinkinPattern(double value) {
      this.value = value;
    }
  };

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
