package frc.robot.Commands.drive;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;

public class AimAtVisionTarget extends Command {

  private final DriveSubsystem drive;
  private final Vision vision;

  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;

  private final PIDController yawPID = new PIDController(1.7, 0.0, 0.25);

  public AimAtVisionTarget(
      DriveSubsystem drive,
      Vision vision,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {
    this.drive = drive;
    this.vision = vision;
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;

    addRequirements(drive);

    yawPID.enableContinuousInput(-Math.PI, Math.PI);
    yawPID.setTolerance(Math.toRadians(1.0));
  }

  @Override
  public void initialize() {
    yawPID.reset();
  }

  @Override
  public void execute() {
    double xSpeed = xSupplier.getAsDouble();
    double ySpeed = ySupplier.getAsDouble();

    double omega = 0.0;

    var yawOpt = vision.getTargetYawErrorRadians();
    if (yawOpt.isPresent()) {
      double yawError = yawOpt.getAsDouble();
      omega = yawPID.calculate(yawError, 0.0);
      omega = MathUtil.clamp(omega, -3.0, 3.0);
    }

    drive.drive(
        xSpeed,
        ySpeed,
        omega,
        false);
  }

  @Override
  public boolean isFinished() {
    return false; // run while held
  }

  @Override
  public void end(boolean interrupted) {
    drive.drive(0.0, 0.0, 0.0, false);
  }
}
