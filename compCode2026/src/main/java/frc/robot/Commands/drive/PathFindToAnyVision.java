package frc.robot.Commands.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;
import com.pathplanner.lib.auto.AutoBuilder;

public class PathFindToAnyVision extends Command {

    @SuppressWarnings("unused")
    private final DriveSubsystem drive;
    private final Vision vision;
    private final double distanceMeters;
    private Command pathCommand;

    public PathFindToAnyVision(DriveSubsystem drive, Vision vision, double distanceMeters) {
        this.drive = drive;
        this.vision = vision;
        this.distanceMeters = distanceMeters;
        addRequirements(drive);
    }

    @Override
    public void initialize() {
        Pose2d targetPose = vision.getBestTagPose2d();

        if (targetPose == null) {
            pathCommand = null; // no valid target
            return;
        }

        Pose2d goalPose = targetPose.plus(
                new Transform2d(new Translation2d(-distanceMeters, 0.0), targetPose.getRotation()));

        pathCommand = AutoBuilder.pathfindToPose(goalPose,
                Constants.DriveConstants.PathPlannerConstants.pathConstraints);
        pathCommand.initialize();
    }

    @Override
    public void execute() {
        if (pathCommand != null) {
            pathCommand.execute();
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (pathCommand != null) {
            pathCommand.end(interrupted);
        }
    }

    @Override
    public boolean isFinished() {
        return pathCommand == null || pathCommand.isFinished();
    }
}
