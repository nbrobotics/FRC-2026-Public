package frc.robot.Commands.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.DriveSubsystem;

public class PathfindToVision {

    public static Command create(
            DriveSubsystem drive,
            Pose2d tagPose) {

        // Step 1: compute the standoff position (2.5m behind the tag, along the tag's facing direction)
        Translation2d offset = new Translation2d(
                Constants.DriveConstants.STANDOFF_METERS, 0)
                .rotateBy(tagPose.getRotation()); // rotate offset into field frame

        Translation2d targetTranslation = tagPose.getTranslation().plus(offset);

        // Step 2: robot should face 180° from the tag's facing direction (i.e. face the tag)
        Rotation2d targetHeading = tagPose.getRotation().rotateBy(Rotation2d.fromDegrees(180));

        // Step 3: build the goal pose explicitly — never rely on Transform2d for heading
        Pose2d targetPose = new Pose2d(targetTranslation, targetHeading);

        return AutoBuilder.pathfindToPose(
                targetPose,
                Constants.DriveConstants.PathPlannerConstants.pathConstraints);
    }
}