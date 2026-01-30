package frc.robot.Commands;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;

public class TurnToVisionTarget extends Command {

  private final DriveSubsystem drive;
  private final Vision vision;

  private final PIDController yawPID =
      new PIDController(3.5, 0.0, 0.25); // tune later

  public TurnToVisionTarget(DriveSubsystem drive, Vision vision) {
    this.drive = drive;
    this.vision = vision;
    addRequirements(drive);

    yawPID.enableContinuousInput(-Math.PI, Math.PI);
    yawPID.setTolerance(Math.toRadians(1.0)); // 1 degree
  }

  @Override
  public void initialize() {
    yawPID.reset();
  }

  @Override
  public void execute() {
    var yawOpt = vision.getTargetYawErrorRadians();

    // No target → don't rotate
    if (yawOpt.isEmpty()) {
      drive.drive(0.0, 0.0, 0.0, true);
      return;
    }

    double yawError = yawOpt.getAsDouble();

    double omega =
        yawPID.calculate(yawError, 0.0);

    // Clamp rotation speed
    omega = MathUtil.clamp(omega, -3.0, 3.0);

    drive.drive(
        0.0,   // no translation
        0.0,
        omega,
        true
    );
  }

  @Override
  public boolean isFinished() {
    return yawPID.atSetpoint();
  }

  @Override
  public void end(boolean interrupted) {
    drive.drive(0.0, 0.0, 0.0, true);
  }
}
