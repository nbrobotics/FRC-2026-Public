package frc.robot.Commands.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.util.FieldConstants;

/**
 * Aligns the robot to a fixed offset in front of AprilTag 26 (the near hub
 * face) using PathPlanner's pathfindToPose. Vision pose is seeded at command
 * start.
 *
 * <p>Bind with whileTrue() — cancels on button release, or finishes naturally
 * when PathPlanner reaches the goal pose.
 */
public class AlignToTagCommand extends SequentialCommandGroup {

  /** The AprilTag ID to align to. */
  private static final int TARGET_TAG_ID = 26;

  /** Distance in meters to stop in front of the tag face. */
  private static final double OFFSET_METERS = 1.75;

  // PathPlanner pathfinding constraints — tune to your robot
  private static final double MAX_VELOCITY_MPS       = 1.0;
  private static final double MAX_ACCELERATION_MPS2  = 3.0;
  private static final double MAX_ANGULAR_VEL_RPS    = Units.degreesToRadians(180);
  private static final double MAX_ANGULAR_ACCEL_RPS2 = Units.degreesToRadians(720);

  /**
   * Constructs the alignment command.
   *
   * @param drive  The drive subsystem (MaxSwerve)
   * @param vision The vision subsystem
   */
  public AlignToTagCommand(DriveSubsystem drive, Vision vision) {
    addCommands(
        // Step 1: Seed pose estimator with best vision estimate before moving.
        Commands.runOnce(() -> seedPoseFromVision(drive, vision)),

        // Step 2: Pathfind to 1.75m in front of tag 26.
        buildPathfindCommand()
    );
  }

  /**
   * Seeds the robot's odometry with the best available vision pose estimate.
   * If no vision pose is available, odometry is left unchanged.
   */
  private static void seedPoseFromVision(DriveSubsystem drive, Vision vision) {
    vision.getBestVisionPose().ifPresent(pose -> {
      System.out.println("[AlignToTagCommand] Seeding pose from vision: " + pose);
      drive.resetOdometry(pose);
    });
  }

  /**
   * Builds the PathPlanner pathfindToPose command. The tag pose is pulled
   * directly from the field layout, so camera visibility is not required.
   */
  private static Command buildPathfindCommand() {
    var tagPoseOpt = FieldConstants.AprilTagLayoutType.OFFICIAL
        .getLayout()
        .getTagPose(TARGET_TAG_ID);

    if (tagPoseOpt.isEmpty()) {
      System.err.println("[AlignToTagCommand] Tag " + TARGET_TAG_ID
          + " not found in field layout. Check your 2026-official.json.");
      return Commands.none();
    }

    Pose2d tagPose = tagPoseOpt.get().toPose2d();
    Pose2d goalPose = computeGoalPose(tagPose);

    System.out.println("[AlignToTagCommand] Goal pose: " + goalPose);

    PathConstraints constraints = new PathConstraints(
        MAX_VELOCITY_MPS,
        MAX_ACCELERATION_MPS2,
        MAX_ANGULAR_VEL_RPS,
        MAX_ANGULAR_ACCEL_RPS2);

    return AutoBuilder.pathfindToPose(goalPose, constraints);
  }

  /**
   * Computes the goal pose 1.75m directly in front of the tag's face,
   * with the robot oriented to face the tag.
   *
   * <p>AprilTag poses face outward from their field element (+X axis points
   * away from the element). We step back OFFSET_METERS along that axis and
   * rotate the robot 180° so it faces inward toward the tag.
   *
   * @param tagPose Field-relative Pose2d of the AprilTag
   * @return Goal Pose2d for the robot
   */
  private static Pose2d computeGoalPose(Pose2d tagPose) {
    Transform2d offset = new Transform2d(
        new Translation2d(OFFSET_METERS, 0.0),
        Rotation2d.fromDegrees(180.0));

    return tagPose.transformBy(offset);
  }
}