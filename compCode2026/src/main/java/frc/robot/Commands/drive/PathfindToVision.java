package frc.robot.Commands.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.DriveSubsystem;

public class PathfindToVision {

    public static Command create(
            DriveSubsystem drive,
            Pose2d tagPose) {
        // Offset so we don’t ram the tag
        Pose2d targetPose = tagPose.plus(
                new Transform2d(
                        new Translation2d(-1.0, 0.0), // 1m in front
                        tagPose.getRotation()));

        return AutoBuilder.pathfindToPose(
                targetPose,
                Constants.DriveConstants.PathPlannerConstants.pathConstraints);
    }
}