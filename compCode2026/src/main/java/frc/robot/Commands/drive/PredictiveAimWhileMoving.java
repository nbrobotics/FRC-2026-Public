package frc.robot.Commands.drive;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.util.FieldConstants;

public class PredictiveAimWhileMoving extends Command {

    private final DriveSubsystem drive;
    private final DoubleSupplier xSupplier;
    private final DoubleSupplier ySupplier;

    private final PIDController headingPID = new PIDController(2.5, 0.05, 0.15);

    public PredictiveAimWhileMoving(
        DriveSubsystem drive,
        DoubleSupplier xSupplier,
        DoubleSupplier ySupplier) {

        this.drive = drive;
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;

        addRequirements(drive);

        
        headingPID.enableContinuousInput(-Math.PI, Math.PI);
        headingPID.setTolerance(Math.toRadians(1.5));
    }

    @Override
    public void initialize() {
        headingPID.reset();
    }

    @Override
    public void execute() {

        // Driver translation inputs
        double xSpeed = xSupplier.getAsDouble();
        double ySpeed = ySupplier.getAsDouble();

        Pose2d pose = drive.getPose();

        // Select correct hub based on alliance
        double hubX = FieldConstants.Hub.topCenterPoint.getX();
        double hubY = FieldConstants.Hub.topCenterPoint.getY();

        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red) {
            hubX = FieldConstants.fieldLength - hubX;
        }

        // Vector from robot to hub
        double dx = hubX - pose.getX();
        double dy = hubY - pose.getY();
        double distance = Math.hypot(dx, dy);

        // Approximate flight time (tuning constant)
        double shooterVelocity = 5.0; // meters/sec
        double flightTime = distance / shooterVelocity;

        // Compute field-relative robot velocity using robot-relative speeds
        ChassisSpeeds robotSpeeds = drive.getRobotRelativeSpeeds();
        double headingRad = pose.getRotation().getRadians();
        double vx = robotSpeeds.vxMetersPerSecond * Math.cos(headingRad)
                  - robotSpeeds.vyMetersPerSecond * Math.sin(headingRad);
        double vy = robotSpeeds.vxMetersPerSecond * Math.sin(headingRad)
                  + robotSpeeds.vyMetersPerSecond * Math.cos(headingRad);

        // Lead compensation
        double leadX = vx * flightTime;
        double leadY = vy * flightTime;

        double correctedDx = dx + leadX;
        double correctedDy = dy + leadY;

        // Compute desired heading
        double targetAngle = Math.atan2(correctedDy, correctedDx);

        double currentHeading = pose.getRotation().getRadians();

        double error = targetAngle - currentHeading;
        // Normalize to [-π, π]
        error = MathUtil.angleModulus(error);

        double omega = headingPID.calculate(error, 0.0);
        omega = MathUtil.clamp(omega, -4.0, 4.0);

        // Drive robot
        drive.drive(
            xSpeed,
            ySpeed,
            omega,
            true // field-relative driving
        );
    }

    @Override
    public boolean isFinished() {
        return false;
    }

    @Override
    public void end(boolean interrupted) {
        drive.drive(0, 0, 0, false);
    }
}