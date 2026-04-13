// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.PS4Controller.Button;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.IntakeConstants.PivotState;
import frc.robot.Constants.ShooterConstants.ShooterState;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LEDSubsystem;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.Commands.setIntakePivot;
import frc.robot.Commands.drive.TurnToVisionTarget;
import frc.robot.Commands.shooter.setShooterStateAuto;
import frc.robot.Commands.shooter.setShooterStateTele;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.DriverStation;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
        // The robot's subsystems
        private final DriveSubsystem m_robotDrive = new DriveSubsystem();
        private final ShooterSubsystem m_shooter = new ShooterSubsystem();
        private final IntakeSubsystem m_intake = new IntakeSubsystem();
        private final Vision vision;
        private final LEDSubsystem leds = new LEDSubsystem();

        // The driver's controller
        XboxController m_driverController = new XboxController(OIConstants.kDriverControllerPort);
        XboxController m_operatorController = new XboxController(OIConstants.kOperatorControllerPort);

        private final SendableChooser<Command> autoChooser;

        private final Field2d field;

        /**
         * The container for the robot. Contains subsystems, OI devices, and commands.
         */
        public RobotContainer() {

                switch (Constants.currentMode) {
                        case REAL:
                                // Real robot, instantiate hardware IO implementations
                                vision = new Vision(
                                                m_robotDrive::addVisionData,
                                                // new VisionIOPhotonVision(
                                                // "rightCamera",
                                                // new Transform3d(
                                                // new Translation3d(-0.4, 0.0, 0.5),
                                                // new Rotation3d(0, Math.toRadians(0),
                                                // Math.toRadians(0))),
                                                // m_robotDrive::getVisionParameters),
                                                new VisionIOPhotonVision(
                                                                "leftCamera",
                                                                new Transform3d(
                                                                                new Translation3d(-0.4, 0.0, -0.0),
                                                                                new Rotation3d(Math.toRadians(30),
                                                                                                Math.toRadians(0),
                                                                                                Math.toRadians(0))),
                                                                m_robotDrive::getVisionParameters));
                                break;

                        case SIM:
                                vision = new Vision(
                                                m_robotDrive::addVisionData,
                                                new VisionIO() {
                                                });
                                break;

                        default:
                                // Replayed robot, disable IO implementations
                                // (Use same number of dummy implementations as the real robot)
                                vision = new Vision(
                                                m_robotDrive::addVisionData,
                                                new VisionIO() {
                                                },
                                                new VisionIO() {
                                                });
                                break;
                }

                NamedCommands.registerCommand("fireBall", new setShooterStateAuto(m_shooter, m_intake));
                NamedCommands.registerCommand("stopBall", new RunCommand(() -> m_shooter.stopShooter(), m_shooter));
                // NamedCommands.registerCommand("stopBall", new setShooterState(m_shooter,
                // ShooterState.IDLE));

                NamedCommands.registerCommand("stopFeeders", new RunCommand(() -> m_shooter.stopFeeders(), m_shooter));
                NamedCommands.registerCommand("runFeeders", new RunCommand(() -> m_shooter.runFeeders(), m_shooter));
                NamedCommands.registerCommand("alignToTarget", new TurnToVisionTarget(m_robotDrive, vision));
                NamedCommands.registerCommand("intakeDown", new setIntakePivot(m_intake, PivotState.INTAKE_DOWN));
                NamedCommands.registerCommand("runIntake", new RunCommand(() -> m_intake.runIntake(), m_intake));
                NamedCommands.registerCommand("stopIntake", new RunCommand(() -> m_intake.stopIntake(), m_intake));

                // Configure the button bindings
                configureButtonBindings();

                autoChooser = AutoBuilder.buildAutoChooser();
                SmartDashboard.putData("Auto Chooser", autoChooser);

                field = new Field2d();
                SmartDashboard.putData("Field", field);

                // Logging callback for current robot pose
                PathPlannerLogging.setLogCurrentPoseCallback((pose) -> {
                        // Do whatever you want with the pose here
                        field.setRobotPose(pose);
                });

                // Logging callback for target robot pose
                PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
                        // Do whatever you want with the pose here
                        field.getObject("target pose").setPose(pose);
                });

                // Logging callback for the active path, this is sent as a list of poses
                PathPlannerLogging.setLogActivePathCallback((poses) -> {
                        // Do whatever you want with the poses here
                        field.getObject("path").setPoses(poses);
                });

                // Configure default commands
                m_robotDrive.setDefaultCommand(
                                // The left stick controls translation of the robot.
                                // Turning is controlled by the X axis of the right stick.
                                new RunCommand(
                                                () -> m_robotDrive.drive(
                                                                -MathUtil.applyDeadband(m_driverController.getLeftY(),
                                                                                OIConstants.kDriveDeadband),
                                                                -MathUtil.applyDeadband(m_driverController.getLeftX(),
                                                                                OIConstants.kDriveDeadband),
                                                                -MathUtil.applyDeadband(m_driverController.getRightX(),
                                                                                OIConstants.kDriveDeadband),
                                                                false),
                                                m_robotDrive));

                leds.setDefaultCommand(Commands.run(() -> {
                        boolean readyToShoot = vision.getDistanceToTargetMeters().isPresent() &&
                                        vision.getTargetYawErrorRadians().isPresent() &&
                                        vision.getDistanceToTargetMeters()
                                                        .getAsDouble() >= Constants.ShooterConstants.SHOOT_RANGE_MIN
                                        &&
                                        vision.getDistanceToTargetMeters()
                                                        .getAsDouble() <= Constants.ShooterConstants.SHOOT_RANGE_MAX
                                        &&
                                        Math.abs(Math.toDegrees(vision.getTargetYawErrorRadians()
                                                        .getAsDouble())) <= Constants.ShooterConstants.SHOOT_YAW_TOLERANCE;

                        var alliance = DriverStation.getAlliance();
                        boolean isRed = alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;

                        if (readyToShoot) {
                                leds.setAligned(); // green when aligned
                        } else if (isRed) {
                                leds.setIdleRed();
                        } else {
                                leds.setIdleBlue();
                        }
                }, leds).ignoringDisable(true));
        }

        /**
         * Use this method to define your button->command mappings. Buttons can be
         * created by
         * instantiating a {@link edu.wpi.first.wpilibj.GenericHID} or one of its
         * subclasses ({@link
         * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then calling
         * passing it to a
         * {@link JoystickButton}.
         */
        private void configureButtonBindings() {
                // Zero heading when START is pressed
                new JoystickButton(m_driverController, XboxController.Button.kStart.value)
                                .whileTrue(new InstantCommand(
                                                () -> m_robotDrive.zeroHeading(),
                                                m_robotDrive));

                new Trigger(() -> RobotController.getBatteryVoltage() < 8.5)
                                .onTrue(new InstantCommand(() -> leds.setLowBattery()));

                new Trigger(() -> {
                        double t = DriverStation.getMatchTime();
                        return t > 0 && t <= 15;
                }).onTrue(new InstantCommand(() -> leds.setEndgame()));

                new Trigger(() -> m_driverController.getLeftTriggerAxis() > 0.5)
                                .whileTrue(new RunCommand(
                                                () -> m_robotDrive.drive(
                                                                -MathUtil.applyDeadband(m_driverController.getLeftY(),
                                                                                OIConstants.kDriveDeadband) / 6,
                                                                -MathUtil.applyDeadband(m_driverController.getLeftX(),
                                                                                OIConstants.kDriveDeadband) / 6,
                                                                -MathUtil.applyDeadband(m_driverController.getRightX(),
                                                                                OIConstants.kDriveDeadband) / 6,
                                                                false),
                                                m_robotDrive));

                new JoystickButton(m_driverController, Button.kR1.value)
                                .onTrue(new setIntakePivot(m_intake, PivotState.INTAKE_DOWN));

                // new JoystickButton(m_driverController, Button.kL1.value)
                //                 .onTrue(new setIntakePivot(m_intake, PivotState.INTAKE_UP));

                new JoystickButton(m_driverController, XboxController.Button.kB.value)
                                .onTrue(new RunCommand(
                                                () -> m_intake.resetEncoder(),
                                                m_intake));

                new JoystickButton(m_driverController, XboxController.Button.kX.value)
                                .whileTrue(new RunCommand(
                                                () -> m_robotDrive.setX(),
                                                m_intake));

                new Trigger(() -> m_driverController.getRightTriggerAxis() > 0.5)
                                .whileTrue(new RunCommand(
                                                () -> m_intake.runIntake(),
                                                m_intake));

                new Trigger(() -> m_driverController.getRightTriggerAxis() == 0)
                                .whileTrue(new RunCommand(
                                                () -> m_intake.stopIntake(),
                                                m_intake));

                new JoystickButton(m_driverController, XboxController.Button.kLeftBumper.value)
                                .whileTrue(new RunCommand(
                                                () -> m_intake.reverseIntake(),
                                                m_shooter));

                new JoystickButton(m_driverController, XboxController.Button.kLeftBumper.value)
                                .whileFalse(new RunCommand(
                                                () -> m_intake.stopIntake(),
                                                m_shooter));

                // Set shooter states when right trigger is held
                new Trigger(() -> m_operatorController.getRightTriggerAxis() > 0.5)
                                .whileTrue(new setShooterStateTele(m_shooter, m_intake));

                new JoystickButton(m_operatorController, XboxController.Button.kA.value)
                                .onTrue(new InstantCommand(
                                                () -> m_shooter.setDesiredState(ShooterState.SHORT_SHOT),
                                                m_shooter));

                new JoystickButton(m_operatorController, XboxController.Button.kB.value)
                                .onTrue(new InstantCommand(
                                                () -> m_shooter.setDesiredState(ShooterState.LONG_SHOT),
                                                m_shooter));

                new Trigger(() -> m_operatorController.getRightTriggerAxis() > 0.5)
                .whileTrue(Commands.run(() -> {
                        if (m_shooter.getCurrentShooterState() == ShooterState.SHORT_SHOT) {
                                leds.setShootingShort();
                        } else if (m_shooter.getCurrentShooterState() == ShooterState.LONG_SHOT) {
                                leds.setShootingLong();
                        } else {
                                leds.setShootingLong(); 
                        }
                }, leds));

                new Trigger(() -> m_operatorController.getRightTriggerAxis() == 0.0)
                                .whileTrue(new RunCommand(
                                                () -> m_shooter.stopFeeders(),
                                                m_shooter));

                new Trigger(() -> m_operatorController.getLeftTriggerAxis() > 0.5)
                                .whileTrue(new RunCommand(
                                                () -> m_shooter.reverseShooter(),
                                                m_shooter));

                new Trigger(() -> m_operatorController.getLeftTriggerAxis() == 0.0)
                                .whileTrue(new RunCommand(
                                                () -> m_shooter.stopShooter(),
                                                m_shooter));

                new JoystickButton(m_operatorController, XboxController.Button.kLeftBumper.value)
                                .whileTrue(new RunCommand(
                                                () -> m_shooter.unjamFeeders(),
                                                m_shooter));

                // new JoystickButton(m_operatorController, XboxController.Button.kLeftBumper.value)
                //                 .whileTrue(new RunCommand(
                //                                 () -> m_shooter.reverseShooter(),
                //                                 m_shooter));

                new JoystickButton(m_operatorController, XboxController.Button.kLeftBumper.value)
                                .onFalse(new RunCommand(
                                                () -> m_shooter.stopFeeders(),
                                                m_shooter));

                // new JoystickButton(m_operatorController, XboxController.Button.kLeftBumper.value)
                //                 .onFalse(new RunCommand(
                //                                 () -> m_shooter.stopShooter(),
                //                                 m_shooter));

                new JoystickButton(m_driverController, XboxController.Button.kA.value)
                                .whileTrue(Commands.run(leds::fillHopper, leds));
        }

        /**
         * Use this to pass the autonomous command to the main {@link Robot} class.
         *
         * @return the command to run in autonomous
         */
        public Command getAutonomousCommand() {

                return autoChooser.getSelected();
        }
}
