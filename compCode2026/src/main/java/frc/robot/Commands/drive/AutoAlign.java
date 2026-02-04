package frc.robot.Commands.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.Constants;

public class AutoAlign extends SequentialCommandGroup {

    public AutoAlign(
            DriveSubsystem drive,
            Vision vision,
            Pose2d tagPose) {

        // Offset from the AprilTag so we aim from the correct spot
        Pose2d approachPose = tagPose.plus(
                new Transform2d(
                        new Translation2d(-1.0, 0.0), // meters in front of tag
                        tagPose.getRotation()));

        Command pathfind = AutoBuilder.pathfindToPose(
                approachPose,
                Constants.DriveConstants.PathPlannerConstants.pathConstraints);

        Command aim = new TurnToVisionTarget(drive, vision)
                .withTimeout(1.0); // safety timeout

        addCommands(pathfind, aim);
    }
}