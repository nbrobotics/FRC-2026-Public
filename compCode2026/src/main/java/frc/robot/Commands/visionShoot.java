// package frc.robot.Commands;

// import edu.wpi.first.wpilibj2.command.Command;
// import frc.robot.subsystems.shooter.ShooterSubsystem;
// import frc.robot.subsystems.vision.Vision;
// import frc.robot.Constants.ShooterConstants;
// import frc.robot.Constants.ShooterConstants.ShooterState;

// public class visionShoot extends Command {

//     private final ShooterSubsystem shooter;
//     private final Vision vision;

//     public visionShoot(ShooterSubsystem shooter, Vision vision) {
//         this.shooter = shooter;
//         this.vision = vision;

//         addRequirements(shooter);
//     }

//     @Override
//     public void initialize() {
//         shooter.setShooterState(ShooterState.VISION);
//     }

//     @Override
//     public void execute() {
//         if (!vision.hasTarget()) {
//             return;
//         } else {
//             double distanceMeters = vision.get
//         }
//     }

// }