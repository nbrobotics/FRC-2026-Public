package frc.robot.Commands.drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;

public class AlignToTagCommand extends Command {

    // --- Configuration ---
    private static final double STANDOFF_METERS = 2.5; // Distance to stop in front of tag
    private final int targetTagID;
    private static final PathConstraints CONSTRAINTS = new PathConstraints(
        3.0, 2.5,
        Math.toRadians(540), Math.toRadians(720)
    );

    private final DriveSubsystem drive;
    private final Vision vision;

    private Command pathCommand = null;
    private boolean validTarget = false;

    public AlignToTagCommand(DriveSubsystem drive, Vision vision, int targetTagID) {
        this.drive = drive;
        this.vision = vision;
        this.targetTagID = targetTagID;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        validTarget = false;
        pathCommand = null;

        // getBestTagPose2d() returns null if no tag is visible
        Pose2d tagPose = vision.getTagPose2d(targetTagID);
        if (tagPose == null) {
            System.out.println("[AlignToTag] No tag visible on init, aborting.");
            return;
        }

        // Offset backward from the tag by standoff distance, facing toward it
        Pose2d goalPose = tagPose.transformBy(
            new Transform2d(
                new Translation2d(-STANDOFF_METERS, 0.0),
                new Rotation2d(Math.PI)
            )
        );

        pathCommand = AutoBuilder.pathfindToPose(goalPose, CONSTRAINTS, 0.0);
        pathCommand.schedule();
        validTarget = true;

        System.out.println("[AlignToTag] Pathfinding to: " + goalPose);
    }

    @Override
    public void execute() {
        // Cancel if tag is lost mid-path
        if (validTarget && vision.getTagPose2d(targetTagID) == null) {
            System.out.println("[AlignToTag] Tag lost mid-path, cancelling.");
            cancel();
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (pathCommand != null) {
            pathCommand.cancel();
        }
    }

    @Override
    public boolean isFinished() {
        if (!validTarget) return true;
        if (pathCommand == null) return true;
        return pathCommand.isFinished();
    }
}