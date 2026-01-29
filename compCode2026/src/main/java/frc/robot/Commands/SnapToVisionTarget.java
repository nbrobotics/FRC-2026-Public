package frc.robot.Commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.vision.Vision;

public class SnapToVisionTarget extends Command {
  private final DriveSubsystem drive;
  private final Vision vision;
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;

  public SnapToVisionTarget(
      DriveSubsystem drive,
      Vision vision,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {

    this.drive = drive;
    this.vision = vision;
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;

    addRequirements(drive);
  }

  @Override
  public void execute() {
    var yawOpt = vision.getBestTargetYawRadians();

    double omega = 0.0;

    if (yawOpt.isPresent()) {
      omega = drive.calculateSnapOmega(yawOpt.getAsDouble());
    }

    drive.drive(
        xSupplier.getAsDouble(),
        ySupplier.getAsDouble(),
        omega / 1,
        false
    );
  }

//   @Override
//   public boolean isFinished() {
//     return vision.getBestTargetYawRadians().isPresent()
//         && drive.atVisionTarget();
//   }

  @Override
  public void end(boolean interrupted) {
    drive.drive(0, 0, 0, false);
  }
}

    