package frc.robot.Commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;

public class TurnToVisionTarget extends Command {

  private final DriveSubsystem drive;
  private final Vision vision;

  private final PIDController turnPID =
      new PIDController(4.0, 0.0, 0.2); // tune me

  public TurnToVisionTarget(DriveSubsystem drive, Vision vision) {
    this.drive = drive;
    this.vision = vision;

    turnPID.enableContinuousInput(-Math.PI, Math.PI);
    turnPID.setTolerance(Math.toRadians(2.0));

    addRequirements(drive);
  }

  @Override
  public void execute() {
    vision.getBestTargetYawRadians().ifPresent(yaw -> {
      double omega = turnPID.calculate(yaw, 0.0);
      drive.drive(0.0, 0.0, omega, true);
    });
  }

  @Override
  public boolean isFinished() {
    return turnPID.atSetpoint();
  }

  @Override
  public void end(boolean interrupted) {
    drive.drive(0.0, 0.0, 0.0, true);
  }
}