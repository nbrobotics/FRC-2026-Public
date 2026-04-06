# Drivetrain

The drivetrain is a **swerve drive** - four independently steered and driven modules that allow the robot to move in any direction without rotating. It is the foundation of everything else: autonomous paths, vision alignment, and teleop all depend on it working correctly.

## Hardware

| Component | Details |
|---|---|
| Modules | Maxswerve |
| Drive motors | NEO Vortex |
| Steer motors | NEO 550 |
| IMU | NAVX 2 |
| Odometry | `SwerveDrivePoseEstimator` (fuses wheel + vision) |

## How it works

Each swerve module has two motors: one that spins the wheel (drive) and one that rotates the entire module to point in any direction (steer). The four modules are coordinated by `DriveSubsystem`, which takes a desired field-relative velocity and computes the target speed and angle for each module using WPILib's `SwerveDriveKinematics`.

Field-relative driving means the robot always interprets "forward" as toward the far alliance wall, regardless of which way it's facing. This is handled by rotating the input velocity vector by the robot's current heading from the IMU.

## Odometry & pose estimation

We use `SwerveDrivePoseEstimator` instead of basic `SwerveDriveOdometry` because it can fuse vision measurements from PhotonVision into the pose estimate, giving better accuracy during autonomous.

Before running any vision-assisted path (e.g. `PathfindToVision`), we snap the odometry to the best available vision pose:

```java
// Snap odometry to vision before pathfinding
Optional<EstimatedRobotPose> visionPose = vision.getBestVisionPose();
visionPose.ifPresent(p ->
    driveSubsystem.resetOdometry(p.estimatedPose.toPose2d())
);
```

!!! warning "Why we snap before pathfinding"
    PathPlanner plans a path from the robot's *current estimated pose*. If odometry has drifted, the robot will try to follow a path starting from the wrong place and miss the target. Snapping first ensures the path starts from where the robot actually is.

`getBestVisionPose()` prefers **MegaTag2** (multi-tag, more accurate) and falls back to **MegaTag1** (single-tag) if MegaTag2 is unavailable.

## Key constants

These live in `Constants.DriveConstants` (update the values to match your robot):

| Constant | Purpose |
|---|---|
| `kMaxSpeedMetersPerSecond` | Top speed cap used by both teleop and PathPlanner — **must match** PathPlanner's robot config |
| `kTrackWidthMeters` | Distance between left and right modules (used by kinematics) |
| `kWheelBaseMeters` | Distance between front and rear modules |
| `kDriveKinematics` | `SwerveDriveKinematics` instance built from module positions |

!!! danger "Common mistake"
    If you have a `kMaxSpeedMetersPerSecond` in more than one place (e.g. one in `DriveConstants` and one hardcoded in a PathPlanner config), the robot will run at the wrong speed. Keep a single source of truth and reference it everywhere.

## State & default command

`DriveSubsystem` doesn't use an internal state enum — its behavior is fully driven by commands. The default command is the teleop field-relative drive command, which reads joystick inputs and calls `drive()` on every loop iteration.

```java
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
```

## Known issues & future improvements

- [ ] ADIS16470 on SPI can return `getRate() == 0` if the IMU hasn't fully initialized. If the robot spins unexpectedly on enable, power-cycle and re-deploy.
- [ ] PathPlanner linear acceleration shows as zero in telemetry if module offset fields are missing from the robot config JSON. Make sure all four module offsets are filled in.
- [ ] Consider adding a `zeroHeading()` button binding for field re-orientation mid-match.
