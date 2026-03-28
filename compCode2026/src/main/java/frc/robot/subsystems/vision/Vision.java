// Copyright (c) 2025 FRC 5712
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.subsystems.vision;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.LimelightHelpers.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import frc.robot.subsystems.vision.VisionUtil.VisionData;
import frc.robot.subsystems.vision.VisionUtil.VisionMeasurement;
import frc.robot.subsystems.vision.VisionUtil.VisionMode;
import frc.robot.util.FieldConstants;
import java.util.OptionalDouble;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;

/**
 * Subsystem that handles vision processing from multiple cameras using
 * AprilTags. Processes data
 * from MegaTag1 and MegaTag2 vision systems, validates measurements, and
 * provides filtered vision
 * data to the robot's pose estimator.
 */
public class Vision extends SubsystemBase {

  private static final VisionMode MODE = VisionMode.MA;
  private static final String VISION_PATH = "Vision/Camera";

  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final Alert[] disconnectedAlerts;

  private boolean readyToShoot = false;

  /**
   * Lists to store vision measurements and poses. These are maintained at the
   * class level to allow
   * for logging during both real and simulation operation.
   */
  private List<VisionMeasurement> measurements = new ArrayList<>();

  private List<Pose3d> tagPoses = new ArrayList<>();
  private List<Pose3d> acceptedTagPoses = new ArrayList<>();
  private List<Pose3d> rejectedTagPoses = new ArrayList<>();
  private List<Pose3d> robotPoses = new ArrayList<>();
  private List<Pose3d> acceptedPoses = new ArrayList<>();
  private List<Pose3d> rejectedPoses = new ArrayList<>();

  /**
   * Creates a new Vision subsystem.
   *
   * @param consumer Callback interface for processed vision measurements
   * @param io       Array of VisionIO interfaces for each camera
   */
  public Vision(VisionConsumer consumer, VisionIO... io) {
    System.out.println("[Init] Creating Vision");
    this.consumer = consumer;
    this.io = io;

    // Initialize input arrays for each camera
    inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    // Initialize disconnection alerts for each camera
    disconnectedAlerts = new Alert[io.length];
    for (int i = 0; i < inputs.length; i++) {
      disconnectedAlerts[i] = new Alert(String.format("Vision camera %d is disconnected.", i), AlertType.kWarning);
    }
  }

  @Override
public void periodic() {
  // Update inputs and check connection status for each camera
  for (int i = 0; i < io.length; i++) {
    io[i].updateInputs(inputs[i]);
    disconnectedAlerts[i].set(!inputs[i].connected);
    Logger.processInputs(VISION_PATH + i, inputs[i]);
  }

  // Process vision data and send to consumer
  VisionData visionData = processAllCameras();
  logSummary(visionData);
  consumer.accept(sortMeasurements(visionData.measurements()));

  // SmartDashboard telemetry
  getDistanceToTargetMeters().ifPresentOrElse(
      dist -> SmartDashboard.putNumber("Vision/DistanceToTarget_m", dist),
      () -> SmartDashboard.putNumber("Vision/DistanceToTarget_m", -1.0));

  getDistanceToTargetMeters().ifPresent(dist -> {
    double rpm = calculateShooterRPM(dist);
    SmartDashboard.putNumber("Vision/TargetShooterRPM", rpm);
});



  getTargetYawErrorRadians().ifPresentOrElse(
      yaw -> {
        SmartDashboard.putNumber("Vision/YawError_rad", yaw);
        SmartDashboard.putNumber("Vision/YawError_deg", Math.toDegrees(yaw));
      },
      () -> {
        SmartDashboard.putNumber("Vision/YawError_rad", 0.0);
        SmartDashboard.putNumber("Vision/YawError_deg", 0.0);
      });

    boolean readyToShoot =
    getDistanceToTargetMeters().isPresent() &&
    getTargetYawErrorRadians().isPresent() &&
    getDistanceToTargetMeters().getAsDouble() >= Constants.ShooterConstants.SHOOT_RANGE_MIN &&
    getDistanceToTargetMeters().getAsDouble() <= Constants.ShooterConstants.SHOOT_RANGE_MAX &&
    Math.abs(Math.toDegrees(getTargetYawErrorRadians().getAsDouble())) <= Constants.ShooterConstants.SHOOT_YAW_TOLERANCE;

SmartDashboard.putBoolean("Vision/ReadyToShoot", readyToShoot);
}

public boolean isReadyToShoot() {
    return readyToShoot;
}

  /**
   * Processes vision data from all cameras and combines the results.
   *
   * @return Combined VisionData from all cameras
   */
  private VisionData processAllCameras() {
    return Arrays.stream(inputs)
        .map(input -> processCamera(Arrays.asList(inputs).indexOf(input), input))
        .reduce(VisionData.empty(), VisionData::merge);
  }

  /**
   * Processes vision data from a single camera.
   *
   * @param cameraIndex Index of the camera being processed
   * @param input       Input data from the camera
   * @return Processed VisionData for this camera
   */
  private VisionData processCamera(int cameraIndex, VisionIOInputs input) {
    PoseObservation[] poseObservations = {
        new PoseObservation(input.poseEstimateMT1, input.rawFiducialsMT1),
        new PoseObservation(input.poseEstimateMT2, input.rawFiducialsMT2)
    };

    return Arrays.stream(poseObservations)
        .filter(PoseObservation::isValid)
        .map(observation -> processObservation(cameraIndex, observation))
        .reduce(VisionData.empty(), VisionData::merge);
  }

  /**
   * Processes a single pose observation from a camera.
   *
   * @param cameraIndex Index of the camera that made the observation
   * @param observation The pose observation to process
   * @return Processed VisionData for this observation
   */
  private VisionData processObservation(int cameraIndex, PoseObservation observation) {
    // Clear previous data
    measurements.clear();
    tagPoses.clear();
    acceptedTagPoses.clear();
    rejectedTagPoses.clear();
    robotPoses.clear();
    acceptedPoses.clear();
    rejectedPoses.clear();

    if (Constants.currentMode == Constants.Mode.REAL) {
      return realObservation(cameraIndex, observation);
    } else {
      return simObservation(cameraIndex, observation);
    }
  }

  private VisionData realObservation(int cameraIndex, PoseObservation observation) {
    // Validate measurement against current vision mode criteria
    boolean acceptedVisionMeasurement = MODE.acceptVisionMeasurement(observation);

    // Add to appropriate accepted/rejected lists
    if (acceptedVisionMeasurement) {
      measurements.add(MODE.getVisionMeasurement(observation.poseEstimate()));
    }

    // Create and log vision data
    VisionData data = new VisionData(
        measurements,
        tagPoses,
        acceptedTagPoses,
        rejectedTagPoses,
        robotPoses,
        acceptedPoses,
        rejectedPoses);

    return data;
  }

  /**
   * Computes yaw error to the best visible AprilTag using field geometry.
   * Positive = target is to the left
   * Negative = target is to the right
   *
   * Units: radians
   */
  public OptionalDouble getTargetYawErrorRadians() {
    for (VisionIOInputs input : inputs) {
      if (!input.connected)
        continue;

      // Prefer MegaTag2, fallback to MegaTag1
      var fiducials = input.rawFiducialsMT2.length > 0
          ? input.rawFiducialsMT2
          : input.rawFiducialsMT1;

      if (fiducials.length == 0)
        continue;

      // Use the vision-estimated robot pose
      Pose3d robotPose3d = input.poseEstimateMT2 != null && input.poseEstimateMT2.isValid()
          ? input.poseEstimateMT2.pose()
          : input.poseEstimateMT1.pose();

      var robotPose2d = robotPose3d.toPose2d();

      // Pick closest tag
      var bestTag = fiducials[0];
      double minDist = bestTag.distToCamera();

      for (int i = 1; i < fiducials.length; i++) {
        if (fiducials[i].distToCamera() < minDist) {
          bestTag = fiducials[i];
          minDist = fiducials[i].distToCamera();
        }
      }

      // Get tag field pose
      var tagPoseOpt = FieldConstants.AprilTagLayoutType.OFFICIAL
          .getLayout()
          .getTagPose(bestTag.id());

      if (tagPoseOpt.isEmpty())
        continue;

      var tagPose2d = tagPoseOpt.get().toPose2d();

      // Vector from robot → tag
      double dx = tagPose2d.getX() - robotPose2d.getX();
      double dy = tagPose2d.getY() - robotPose2d.getY();

      // Angle robot must face to look at tag
      Rotation2d targetHeading = new Rotation2d(dx, dy);

      // Yaw error = target heading - robot heading
      return OptionalDouble.of(
          robotPose2d.getRotation().minus(targetHeading).getRadians()

      );
    }

    return OptionalDouble.empty();
  }

  /**
 * Returns the best available vision pose estimate across all cameras,
 * preferring MegaTag2 over MegaTag1. Returns empty if no valid estimate exists.
 */
public Optional<Pose2d> getBestVisionPose() {
    // First pass: try MegaTag2 from any connected camera
    for (VisionIOInputs input : inputs) {
        if (!input.connected) continue;
        if (input.poseEstimateMT2 != null && input.poseEstimateMT2.isValid()) {
            return Optional.of(input.poseEstimateMT2.pose().toPose2d());
        }
    }

    // Second pass: fall back to MegaTag1
    for (VisionIOInputs input : inputs) {
        if (!input.connected) continue;
        if (input.poseEstimateMT1 != null && input.poseEstimateMT1.isValid()) {
            return Optional.of(input.poseEstimateMT1.pose().toPose2d());
        }
    }

    return Optional.empty();
}

  /**
 * Computes the distance from the robot to the closest visible AprilTag.
 *
 * @return Distance in meters, or empty if no tag is visible
 */
public OptionalDouble getDistanceToTargetMeters() {
  for (VisionIOInputs input : inputs) {
    if (!input.connected)
      continue;

    var fiducials = input.rawFiducialsMT2.length > 0
        ? input.rawFiducialsMT2
        : input.rawFiducialsMT1;

    if (fiducials.length == 0)
      continue;

    // Use the vision-estimated robot pose
    Pose3d robotPose3d = input.poseEstimateMT2 != null && input.poseEstimateMT2.isValid()
        ? input.poseEstimateMT2.pose()
        : input.poseEstimateMT1.pose();

    var robotPose2d = robotPose3d.toPose2d();

    // Pick closest tag
    var bestTag = fiducials[0];
    double minDist = bestTag.distToCamera();
    for (int i = 1; i < fiducials.length; i++) {
      if (fiducials[i].distToCamera() < minDist) {
        bestTag = fiducials[i];
        minDist = fiducials[i].distToCamera();
      }
    }

    // Get tag field pose
    var tagPoseOpt = FieldConstants.AprilTagLayoutType.OFFICIAL
        .getLayout()
        .getTagPose(bestTag.id());

    if (tagPoseOpt.isEmpty())
      continue;

    var tagPose2d = tagPoseOpt.get().toPose2d();

    // Euclidean distance on the field plane
    double dx = tagPose2d.getX() - robotPose2d.getX();
    double dy = tagPose2d.getY() - robotPose2d.getY();
    return OptionalDouble.of(Math.sqrt(dx * dx + dy * dy));
  }

  return OptionalDouble.empty();
}

/**
 * Calculates the required flywheel RPM to reach a target at the given
 * horizontal distance using projectile motion physics.
 *
 * @param distanceMeters Horizontal distance to the target in meters
 * @return Required flywheel RPM, clamped to a safe operating range
 */
public static double calculateShooterRPM(double distanceMeters) {
  // --- Physical constants ---
  final double g             = 9.81;           // gravity (m/s²)
  final double launchAngleDeg = 75.0;
  final double launchAngleRad = Math.toRadians(launchAngleDeg);
  final double wheelRadiusM  = 0.0508;         // 4-inch wheel → 2in radius → 0.0508m
  final double heightDeltaM  = 1.3335;         // target height minus shooter exit height
  final double efficiency    = 0.367;           // flywheel-to-projectile velocity transfer
  final double maxDistanceM  = 5.0;            // robot won't shoot beyond this

  // Clamp distance to valid range (avoid divide-by-zero or negative sqrt)
  double d = MathUtil.clamp(distanceMeters, 0.1, maxDistanceM);

  double tanTheta = Math.tan(launchAngleRad);
  double cosTheta = Math.cos(launchAngleRad);

  // Denominator of physics formula — must be positive for a valid trajectory
  double denominator = 2.0 * cosTheta * cosTheta * (d * tanTheta - heightDeltaM);

  if (denominator <= 0) {
    // Distance too short for this angle/height combo — return a minimum safe RPM
    return 1000.0;
  }

  // Required exit velocity (m/s)
  double v = Math.sqrt((g * d * d) / denominator);

  // Convert exit velocity → RPM, accounting for efficiency loss
  double rpm = (v / efficiency) / (2.0 * Math.PI * wheelRadiusM) * 60.0;

  // Clamp to safe mechanical limits of your flywheels
  return MathUtil.clamp(rpm, 1000.0, 6000.0);
}

  public Pose2d getBestTagPose2d() {
    for (VisionIOInputs input : inputs) {
      if (!input.connected)
        continue;

      var fiducials = input.rawFiducialsMT2.length > 0
          ? input.rawFiducialsMT2
          : input.rawFiducialsMT1;

      if (fiducials.length == 0)
        continue;

      // Choose closest tag
      var bestTag = fiducials[0];
      double minDist = bestTag.distToCamera();
      for (int i = 1; i < fiducials.length; i++) {
        if (fiducials[i].distToCamera() < minDist) {
          bestTag = fiducials[i];
          minDist = fiducials[i].distToCamera();
        }
      }

      // Return field-relative Pose2d of tag
      var tagPoseOpt = FieldConstants.AprilTagLayoutType.OFFICIAL.getLayout().getTagPose(bestTag.id());
      if (tagPoseOpt.isPresent()) {
        return tagPoseOpt.get().toPose2d();
      }
    }
    return null; // no valid tag
  }

  /**
 * Returns the field-relative Pose2d of a specific AprilTag by ID,
 * or null if that tag is not currently visible.
 */
public Pose2d getTagPose2d(int tagId) {
    for (VisionIOInputs input : inputs) {
        if (!input.connected) continue;

        var fiducials = input.rawFiducialsMT2.length > 0
            ? input.rawFiducialsMT2
            : input.rawFiducialsMT1;

        for (var tag : fiducials) {
            if (tag.id() == tagId) {
                var tagPoseOpt = FieldConstants.AprilTagLayoutType.OFFICIAL
                    .getLayout()
                    .getTagPose(tagId);
                if (tagPoseOpt.isPresent()) {
                    return tagPoseOpt.get().toPose2d();
                }
            }
        }
    }
    return null; // tag not visible
}

  private VisionData simObservation(int cameraIndex, PoseObservation observation) {
    Pose3d robotPose = observation.poseEstimate().pose();
    robotPoses.add(robotPose);

    // Validate measurement against current vision mode criteria
    boolean acceptedVisionMeasurement = MODE.acceptVisionMeasurement(observation);

    // Process detected AprilTags
    for (var tag : observation.rawFiducials()) {
      FieldConstants.AprilTagLayoutType.OFFICIAL.getLayout()
          .getTagPose(tag.id())
          .ifPresent(
              pose -> {
                tagPoses.add(pose);
                if (acceptedVisionMeasurement) {
                  acceptedTagPoses.add(pose);
                } else {
                  rejectedTagPoses.add(pose);
                }
              });
    }

    // Add to appropriate accepted/rejected lists
    if (acceptedVisionMeasurement) {
      measurements.add(MODE.getVisionMeasurement(observation.poseEstimate()));
      acceptedPoses.add(robotPose);
    } else {
      rejectedPoses.add(robotPose);
    }

    // Create and log vision data
    VisionData data = new VisionData(
        measurements,
        tagPoses,
        acceptedTagPoses,
        rejectedTagPoses,
        robotPoses,
        acceptedPoses,
        rejectedPoses);

    String mtType = observation.poseEstimate().isMegaTag2() ? "/MegaTag2" : "/MegaTag1";
    logCameraData(cameraIndex, mtType, data);

    return data;
  }

  /** Logs vision data for a specific camera and MegaTag type. */
  private void logCameraData(int cameraIndex, String mtType, VisionData data) {
    logPoses(VISION_PATH + cameraIndex + mtType, data);
  }

  /** Logs summary of all vision data. */
  private void logSummary(VisionData data) {
    logPoses("Vision/Summary", data);
  }

  /** Logs pose data to AdvantageKit. */
  private void logPoses(String basePath, VisionData data) {
    Logger.recordOutput(basePath + "/TagPoses", toPose3dArray(data.tagPoses()));
    Logger.recordOutput(basePath + "/TagPosesAccepted", toPose3dArray(data.acceptedTagPoses()));
    Logger.recordOutput(basePath + "/TagPosesRejected", toPose3dArray(data.rejectedTagPoses()));
    Logger.recordOutput(basePath + "/RobotPoses", toPose3dArray(data.robotPoses()));
    Logger.recordOutput(basePath + "/RobotPosesAccepted", toPose3dArray(data.acceptedPoses()));
    Logger.recordOutput(basePath + "/RobotPosesRejected", toPose3dArray(data.rejectedPoses()));
  }

  /** Converts a list of poses to an array. */
  private Pose3d[] toPose3dArray(List<Pose3d> poses) {
    return poses.toArray(new Pose3d[poses.size()]);
  }

  /** Sorts vision measurements by timestamp. */
  private List<VisionMeasurement> sortMeasurements(List<VisionMeasurement> measurements) {
    return measurements.stream()
        .sorted(
            (vm1, vm2) -> Double.compare(
                vm1.poseEstimate().timestampSeconds(), vm2.poseEstimate().timestampSeconds()))
        .toList();
  }

  /** Functional interface for consuming processed vision measurements. */
  @FunctionalInterface
  public static interface VisionConsumer {
    void accept(List<VisionMeasurement> visionMeasurements);
  }
}