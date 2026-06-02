# Drivetrain

The drivetrain is a **swerve drive** — four independently steered and driven modules that let the robot move in any direction without rotating first. It's the foundation of everything else on the robot: autonomous paths, vision alignment, and teleop all depend on it working correctly.

## Hardware

| Component | Details |
|---|---|
| Modules | REV MAXSwerve |
| Drive motors | NEO (via SparkMax) |
| Steer motors | NEO 550 (via SparkMax) |
| IMU | CTRE Pigeon 2 (Phoenix 6 API) |
| Odometry | `SwerveDrivePoseEstimator` (fuses wheel + vision) |

## How it works

Each swerve module has two motors: one that spins the wheel (drive) and one that rotates the entire module to point in any direction (steer). The four modules are coordinated by `DriveSubsystem`, which takes a desired velocity and computes the target speed and angle for each module using WPILib's `SwerveDriveKinematics`.

Field-relative driving means the robot always interprets "forward" as toward the far alliance wall, regardless of which way it's physically facing. This is handled by rotating the input velocity vector by the robot's current heading from the Pigeon 2.

## Odometry & pose estimation

The subsystem maintains **two parallel pose trackers**:

- `m_odometry` — standard `SwerveDriveOdometry`, used as the primary pose source for PathPlanner and general positioning.
- `poseEstimator` — a `SwerveDrivePoseEstimator` that fuses vision measurements from AprilTags for better accuracy during autonomous. Only active on the real robot (`Mode.REAL`), not in simulation or log replay.

Vision measurements are fed into the estimator each loop by calling `addVisionData()` from the vision subsystem. The fused pose is logged via AdvantageKit under the key `EstimatedPose`.

Before running any vision-assisted path, we snap the odometry to the best available vision pose:

```java
// Snap odometry to vision before pathfinding
Optional<EstimatedRobotPose> visionPose = vision.getBestVisionPose();
visionPose.ifPresent(p ->
    driveSubsystem.resetOdometry(p.estimatedPose.toPose2d())
);
```

!!! warning "Why we snap before pathfinding"
    PathPlanner plans a path starting from the robot's *current estimated pose*. If odometry has drifted, the robot will follow a path from the wrong starting point and miss the target. Snapping first ensures the path starts from where the robot actually is.

`getBestVisionPose()` prefers **MegaTag2** (multi-tag, more accurate) and falls back to **MegaTag1** (single-tag) if MegaTag2 is unavailable.

## PathPlanner integration

PathPlanner's `AutoBuilder` is configured in the `DriveSubsystem` constructor. The key tuning values are:

| PID | P | I | D |
|---|---|---|---|
| Translation | 2.789 | 0.001 | 0.0345 |
| Rotation | 0.93 | 0.0 | 0.035 |

The robot config (wheel positions, mass, MOI) is loaded from the PathPlanner GUI settings file via `RobotConfig.fromGUISettings()`. Alliance mirroring is handled automatically — paths are flipped when on the Red alliance.

!!! danger "Common mistake"
    If `kMaxSpeedMetersPerSecond` is defined in more than one place (e.g. in `DriveConstants` and hardcoded in a PathPlanner config), the robot will run at the wrong speed in auto. Keep a single source of truth in `DriveConstants` and reference it everywhere.

## Vision rotation PID

A dedicated `PIDController` (`P=7, I=0, D=0`) is used for snapping to a vision target heading. It's separate from PathPlanner's rotation PID and is only used during vision alignment commands like `AlignToTagCommand`.

```java
// Called by vision alignment commands to get rotation output
double omega = driveSubsystem.calculateSnapOmega(yawErrorRadians);

// Check if we're close enough to the target
boolean aligned = driveSubsystem.atVisionTarget();
```

## State & default command

`DriveSubsystem` doesn't use an internal state machine — its behavior is fully driven by commands. The default command is the teleop field-relative drive command, which reads joystick inputs and calls `drive()` every loop:

```java
m_robotDrive.setDefaultCommand(
    new RunCommand(
        () -> m_robotDrive.drive(
            -MathUtil.applyDeadband(m_driverController.getLeftY(), OIConstants.kDriveDeadband),
            -MathUtil.applyDeadband(m_driverController.getLeftX(), OIConstants.kDriveDeadband),
            -MathUtil.applyDeadband(m_driverController.getRightX(), OIConstants.kDriveDeadband),
            false),
        m_robotDrive));
```

## SmartDashboard outputs

| Key | Description |
|---|---|
| `Gyro X` | Current robot heading in degrees |
| `Gyro Rate` | Current turn rate in degrees/second |
| `Robot Heading` | Heading from the odometry pose |
| `Field` | `Field2d` widget showing robot position and active path |

## Key constants

All constants live in `Constants.DriveConstants`:

| Constant | Purpose |
|---|---|
| `kMaxSpeedMetersPerSecond` | Top speed cap for both teleop and PathPlanner |
| `kMaxAngularSpeed` | Max rotational speed in radians/second |
| `kDriveKinematics` | `SwerveDriveKinematics` instance built from module positions |
| `kGyroCanID` | CAN ID of the Pigeon 2 |
| `kGyroReversed` | Flips turn rate sign if gyro is mounted inverted |

## Known issues & future improvements

- [ ] PathPlanner linear acceleration shows as zero in telemetry if module offset fields are missing from the robot config JSON — make sure all four module offsets are filled in via the PathPlanner GUI.
- [ ] Consider adding a `zeroHeading()` button binding for field re-orientation mid-match.