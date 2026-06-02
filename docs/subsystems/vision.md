# Vision

The vision subsystem processes AprilTag data from one or more cameras to provide two things: **pose estimates** fused into the drivetrain's odometry, and **targeting data** (yaw error, distance, shooter RPM) used during alignment and shooting.

## Hardware & software

| Component | Details |
|---|---|
| Cameras | Arducam (connected to coprocessor) |
| Vision pipeline | PhotonVision |
| AprilTag pipeline | MegaTag1 (single-tag) and MegaTag2 (multi-tag) |
| Pose estimation | `VisionIO` interface layer + `LimelightHelpers`-style pose observations |
| Logging | AdvantageKit (`Logger.recordOutput`) |

## How it works

The `Vision` subsystem takes an array of `VisionIO` interfaces at construction — one per camera. Each loop, it reads pose estimates and raw fiducial data from every camera, validates them against the active `VisionMode`, and forwards accepted measurements to the drivetrain's pose estimator via a `VisionConsumer` callback.

```java
// In RobotContainer — vision feeds directly into the drive subsystem
Vision vision = new Vision(
    driveSubsystem::addVisionData,
    new VisionIOPhotonVision("arducam-front"),
    new VisionIOPhotonVision("arducam-back")
);
```

The `VisionConsumer` is a functional interface — any method that accepts `List<VisionMeasurement>` can be passed in. This keeps vision completely decoupled from the drivetrain.

## MegaTag1 vs MegaTag2

PhotonVision provides two pose estimation strategies. The subsystem always prefers **MegaTag2** (multi-tag) over **MegaTag1** (single-tag):

| | MegaTag1 | MegaTag2 |
|---|---|---|
| Tags used | 1 | Multiple |
| Accuracy | Lower | Higher |
| When used | MegaTag2 unavailable | Preferred |

Whenever a method needs a pose or fiducial data, it checks MegaTag2 first and falls back to MegaTag1 automatically. If neither is available (no tags in view), the method returns `Optional.empty()` or `OptionalDouble.empty()`.

## Pose estimation pipeline

Each loop in `periodic()`:

1. All camera inputs are updated and checked for connection
2. Each camera's MegaTag1 and MegaTag2 observations are validated by the active `VisionMode`
3. Accepted measurements are timestamped and forwarded to the drivetrain's `SwerveDrivePoseEstimator`
4. Measurements are sorted by timestamp before being sent to ensure the estimator receives them in order

!!! note "Real vs simulation"
    Observation processing branches based on `Constants.currentMode`. In simulation, accepted/rejected tag poses and robot poses are all logged to AdvantageKit for visualization in AdvantageScope. On the real robot, only accepted measurements are forwarded to the estimator.

!!! warning "Camera disconnection"
    Each camera gets a WPILib `Alert` that fires automatically in the Driver Station if the camera stops sending data. If you're seeing phantom pose jumps, check whether a camera has silently disconnected — the alert should catch it, but it's worth verifying in PhotonVision's web UI as well.

## Targeting methods

Beyond pose estimation, vision provides real-time targeting data used during alignment and shooting:

### `getTargetYawErrorRadians()`
Returns the angular error in radians between the robot's current heading and the direction to the closest visible AprilTag. Positive = tag is to the left, negative = tag is to the right.

```java
OptionalDouble yaw = vision.getTargetYawErrorRadians();
yaw.ifPresent(err -> driveSubsystem.calculateSnapOmega(err));
```

Used by alignment commands to rotate the robot toward the target.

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
    The `efficiency` value (0.367) is experimentally determined and specific to this robot's flywheels and game piece. If you change wheels, game pieces, or shooter geometry, re-tune this by shooting at known distances and adjusting until it's accurate.

## Ready-to-shoot check

Every loop, `periodic()` evaluates whether the robot is in a valid state to shoot and publishes the result to SmartDashboard:

- A target is visible (distance and yaw error are both present)
- Distance is within `SHOOT_RANGE_MIN` and `SHOOT_RANGE_MAX`
- Yaw error is within `SHOOT_YAW_TOLERANCE`

The thresholds are defined in `Constants.ShooterConstants`.

!!! danger "Known bug — isReadyToShoot() always returns false"
    The `readyToShoot` check in `periodic()` writes to a **local variable** instead of the class field `this.readyToShoot`. As a result, `isReadyToShoot()` always returns `false`. Fix it by changing the assignment in `periodic()` from:
    ```java
    boolean readyToShoot = ...
    ```
    to:
    ```java
    this.readyToShoot = ...
    ```

## Pose lookup methods

| Method | Returns |
|---|---|
| `getBestVisionPose()` | Best available robot pose estimate (`Optional<Pose2d>`) — MegaTag2 preferred |
| `getBestTagPose2d()` | Field-relative pose of the closest visible tag, or `null` if none |
| `getTagPose2d(int tagId)` | Field-relative pose of a specific tag by ID, or `null` if not visible |

`getBestVisionPose()` is called before pathfinding commands to snap odometry to the best known robot position before PathPlanner generates a path.

## AdvantageKit logging

All vision data is logged under `Vision/Camera{N}` per camera and `Vision/Summary` for the combined result:

| Path suffix | Contents |
|---|---|
| `.../TagPoses` | All detected tag poses |
| `.../TagPosesAccepted` | Tags from accepted measurements |
| `.../TagPosesRejected` | Tags from rejected measurements |
| `.../RobotPoses` | All estimated robot poses |
| `.../RobotPosesAccepted` | Robot poses from accepted measurements |
| `.../RobotPosesRejected` | Robot poses from rejected measurements |

Open these in AdvantageScope's 3D field view to visualize which measurements are being accepted or rejected in real time.

## SmartDashboard outputs

| Key | Description |
|---|---|
| `Vision/DistanceToTarget_m` | Distance to closest tag in meters (-1 if none visible) |
| `Vision/TargetShooterRPM` | Calculated flywheel RPM for current distance |
| `Vision/YawError_rad` | Yaw error to target in radians |
| `Vision/YawError_deg` | Yaw error to target in degrees |
| `Vision/ReadyToShoot` | Whether robot is in range and aligned (see bug note above) |

## PhotonVision configuration

Camera pipelines must be configured in PhotonVision's web UI before the vision subsystem will produce valid results. Key settings to verify:

- AprilTag pipeline is active (not a color pipeline)
- Field layout is set to the correct year's layout
- Camera resolution and exposure are tuned for the lighting conditions at your venue

!!! tip
    PhotonVision's web UI is accessible at `http://photonvision.local:5800` when connected to the robot network. If you have multiple cameras, each coprocessor gets its own address — check your network config if one isn't showing up.

## Known issues & future improvements

- [ ] **`isReadyToShoot()` always returns `false`** — see the bug callout above, one-line fix.
- [ ] `getBestTagPose2d()` and `getTagPose2d()` return `null` on miss rather than `Optional<Pose2d>` — callers must null-check. Consider refactoring to `Optional` for consistency.
- [ ] `VisionMode` is hardcoded to `VisionMode.MA` — make it configurable if you want to switch strategies per-match or per-field.