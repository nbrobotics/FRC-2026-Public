# Vision

The vision subsystem processes AprilTag data from one or more cameras to provide two things: **pose estimates** fused into the drivetrain's odometry, and **targeting data** (yaw error, distance, shooter RPM) used during alignment and shooting.

## Hardware & software

| Component | Details |
|---|---|
| Cameras | Limelights (configurable, supports multiple) |
| AprilTag pipeline | MegaTag1 (single-tag) and MegaTag2 (multi-tag) |
| Pose estimation | `LimelightHelpers` + `VisionIO` interface layer |
| Logging | AdvantageKit (`Logger.recordOutput`) |

## How it works

The `Vision` subsystem takes an array of `VisionIO` interfaces at construction — one per camera. Each loop, it reads pose estimates and raw fiducial data from every camera, validates them, and forwards accepted measurements to the drivetrain's pose estimator via a `VisionConsumer` callback.

```java
// In RobotContainer — vision feeds directly into the drive subsystem
Vision vision = new Vision(
    driveSubsystem::addVisionData,
    new VisionIOLimelight("limelight-front"),
    new VisionIOLimelight("limelight-back")
);
```

The `VisionConsumer` is a functional interface — any method that accepts `List<VisionMeasurement>` can be passed in. This keeps vision decoupled from the drivetrain.

## MegaTag1 vs MegaTag2

The subsystem always prefers **MegaTag2** (multi-tag localization) over **MegaTag1** (single-tag). MegaTag2 is more accurate because it uses multiple tags simultaneously to constrain the pose estimate.

| | MegaTag1 | MegaTag2 |
|---|---|---|
| Tags used | 1 | Multiple |
| Accuracy | Lower | Higher |
| When used | MegaTag2 unavailable | Preferred |

Whenever a method needs a pose or fiducial data, it checks MegaTag2 first and falls back to MegaTag1 automatically.

## Pose estimation pipeline

Each loop in `periodic()`:

1. All camera inputs are updated and checked for connection
2. Each camera's MegaTag1 and MegaTag2 observations are validated by the active `VisionMode`
3. Accepted measurements are timestamped and forwarded to the drivetrain's `SwerveDrivePoseEstimator`
4. Measurements are sorted by timestamp before being sent to ensure the estimator receives them in order

!!! note "Real vs simulation"
    Observation processing branches based on `Constants.currentMode`. In simulation, accepted/rejected tag poses and robot poses are all logged to AdvantageKit for visualization. On the real robot, only accepted measurements are forwarded to the estimator.

## Targeting methods

Beyond pose estimation, vision provides real-time targeting data used during alignment and shooting:

### `getTargetYawErrorRadians()`
Returns the angular error in radians between the robot's current heading and the direction to the closest visible AprilTag. Positive = tag is to the left, negative = tag is to the right.

```java
OptionalDouble yaw = vision.getTargetYawErrorRadians();
yaw.ifPresent(err -> driveSubsystem.calculateSnapOmega(err));
```

Used by alignment commands to drive the robot's heading toward the target.

### `getDistanceToTargetMeters()`
Returns the Euclidean distance on the field plane from the robot to the closest visible AprilTag.

```java
OptionalDouble dist = vision.getDistanceToTargetMeters();
```

Used to calculate shooter RPM and determine if the robot is within shoot range.

### `calculateShooterRPM(double distanceMeters)`
A static physics-based calculation that converts a horizontal distance to a required flywheel RPM using projectile motion:

- Launch angle: 75°
- Wheel radius: 2 inches (0.0508m)
- Height delta (target above shooter exit): 1.3335m
- Flywheel-to-projectile velocity efficiency: 36.7%
- Output clamped between 1000–6000 RPM

```java
double rpm = Vision.calculateShooterRPM(distanceMeters);
shooterSubsystem.setVisionRPM(rpm);
```

!!! warning "Efficiency constant"
    The `efficiency` value (0.367) is experimentally determined and specific to this robot's flywheels and game piece. If you change wheels, game pieces, or shooter geometry, this value needs to be re-tuned by testing at known distances.

## Ready-to-shoot check

Every loop, `periodic()` evaluates whether the robot is in a valid state to shoot and publishes the result to SmartDashboard:

```java
boolean readyToShoot =
    distance is present AND
    yaw error is present AND
    distance >= SHOOT_RANGE_MIN AND
    distance <= SHOOT_RANGE_MAX AND
    |yaw error| <= SHOOT_YAW_TOLERANCE;
```

The thresholds `SHOOT_RANGE_MIN`, `SHOOT_RANGE_MAX`, and `SHOOT_YAW_TOLERANCE` are defined in `Constants.ShooterConstants`.

!!! warning "Known bug"
    The `readyToShoot` check in `periodic()` writes to a **local variable**, not the class field `this.readyToShoot`. This means `isReadyToShoot()` always returns `false`. To fix, change the line in `periodic()` to assign to `this.readyToShoot` instead of declaring a new local variable.

## Pose lookup methods

| Method | What it returns |
|---|---|
| `getBestVisionPose()` | Best available robot pose estimate (MegaTag2 preferred) |
| `getBestTagPose2d()` | Field-relative pose of the closest visible tag |
| `getTagPose2d(int tagId)` | Field-relative pose of a specific tag by ID, or null if not visible |

`getBestVisionPose()` is used before pathfinding commands to snap odometry to the best known robot position before PathPlanner generates a path.

## Camera disconnection alerts

Each camera gets a WPILib `Alert` that fires automatically if the camera stops sending data. These appear in the Driver Station and AdvantageScope. No action is needed in code — they update every loop.

## AdvantageKit logging

All vision data is logged under `Vision/Camera{N}` and `Vision/Summary`:

| Path | Contents |
|---|---|
| `.../TagPoses` | All detected tag poses |
| `.../TagPosesAccepted` | Tags from accepted measurements |
| `.../TagPosesRejected` | Tags from rejected measurements |
| `.../RobotPoses` | All estimated robot poses |
| `.../RobotPosesAccepted` | Robot poses from accepted measurements |
| `.../RobotPosesRejected` | Robot poses from rejected measurements |

## SmartDashboard outputs

| Key | Description |
|---|---|
| `Vision/DistanceToTarget_m` | Distance to closest tag in meters (-1 if none) |
| `Vision/TargetShooterRPM` | Calculated flywheel RPM for current distance |
| `Vision/YawError_rad` | Yaw error to target in radians |
| `Vision/YawError_deg` | Yaw error to target in degrees |
| `Vision/ReadyToShoot` | Whether robot is in range and aligned to shoot |

## Known issues & future improvements

- [ ] **`isReadyToShoot()` always returns `false`** — `periodic()` writes to a local variable instead of `this.readyToShoot`. This is a one-line fix.
- [ ] `getBestTagPose2d()` returns `null` when no tag is visible rather than an `Optional` — callers need to null-check. Consider returning `Optional<Pose2d>` for consistency with the rest of the codebase.
- [ ] `getTagPose2d(int tagId)` also returns `null` on miss — same issue.
- [ ] The `VisionMode` is hardcoded to `VisionMode.MA` at the top of the class. If you want to switch modes at runtime or per-match, this needs to be made configurable.