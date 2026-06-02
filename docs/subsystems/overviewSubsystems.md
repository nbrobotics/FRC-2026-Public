# Subsystems Overview

The robot's code is organized into **subsystems** — each one owns a specific piece of hardware and exposes a clean API for commands to use. No subsystem directly controls another; they communicate through `RobotContainer` via commands and triggers.

Here's a quick map of what each subsystem does and how they relate to each other:

```
                        ┌─────────────┐
                        │   Vision    │ ◄── AprilTag cameras
                        └──────┬──────┘
                 pose data     │     targeting data
                 (fused in)    │     (yaw error, distance, RPM)
                        ┌──────▼──────┐
                        │  Drivetrain │ ◄── MAXSwerve modules + Pigeon 2
                        └─────────────┘

              ┌───────────────┐        ┌───────────────┐
              │    Intake     │        │    Shooter    │
              │  (slapdown)   │ ──────►│  (dual flywheel)│
              └───────────────┘        └───────────────┘
                                              ▲
                                       ┌──────┴──────┐
                                       │    LEDs     │ ── reflects robot state
                                       └─────────────┘
```

---

## Drivetrain

**File:** `subsystems/drive/DriveSubsystem.java`

The foundation of the robot. Manages the four REV MAXSwerve modules and a CTRE Pigeon 2 gyro. Handles field-relative teleop driving, pose tracking via wheel odometry, vision-fused pose estimation, and PathPlanner autonomous path following.

**Key interactions:**
- Receives vision measurements from `Vision` every loop via `addVisionData()`
- Used by PathPlanner for all autonomous movement
- Exposes `calculateSnapOmega()` for vision alignment commands to rotate toward a target

[→ Full drivetrain docs](drivetrain.md)

---

## Vision

**File:** `subsystems/vision/Vision.java`

Processes AprilTag data from one or more Limelights. Feeds accepted pose measurements into the drivetrain's `SwerveDrivePoseEstimator` and provides targeting data (yaw error, distance, shooter RPM) for alignment and shooting.

**Key interactions:**
- Pushes pose measurements into `DriveSubsystem` via the `VisionConsumer` callback
- `getTargetYawErrorRadians()` drives heading correction in alignment commands
- `calculateShooterRPM()` feeds into `ShooterSubsystem.setVisionRPM()` before a vision shot
- `getBestVisionPose()` is called before pathfinding to snap odometry to a known position

[→ Full vision docs](vision.md)

---

## Shooter

**File:** `subsystems/shooter/ShooterSubsystem.java`

Controls the dual-flywheel shooter and two feeder motors. Flywheels run closed-loop MAXMotion velocity control on the SparkMax. Supports three shot modes: long, short, and vision-calculated.

**Key interactions:**
- `setVisionRPM()` is called by vision commands with the RPM from `Vision.calculateShooterRPM()`
- `shooterAtSpeed()` is polled by shoot commands to gate feeder activation
- LED patterns (`setShootingLong()` / `setShootingShort()`) are triggered when a shooter state is selected

[→ Full shooter docs](shooter.md)

---

## Intake

**File:** `subsystems/IntakeSubsystem.java`

Controls the slapdown intake — a pivot motor that deploys/retracts the mechanism and a roller motor that collects game pieces. Pivot runs MAXMotion position control; rollers are open-loop.

**Key interactions:**
- `setPivotState()` is called by intake commands to deploy or stow
- `runIntake()` / `stopIntake()` are tied to driver button bindings in `RobotContainer`
- `fillHopper()` LED pattern is triggered when prompting the human player

[→ Full intake docs](intake.md)

---

## LEDs

**File:** `subsystems/LEDSubsystem.java`

Drives two REV Blinkin LED controllers over PWM. Displays robot state to drivers and human players through patterns and colors. The subsystem only knows how to display — all logic for *when* to show each pattern lives in `RobotContainer` via triggers.

**Key interactions:**
- Alliance idle color set on enable based on `DriverStation.getAlliance()`
- `setAligned()` triggered when vision yaw error is within tolerance
- `setLowBattery()` triggered when battery voltage drops below threshold
- `setEndgame()` triggered when match time drops below 30 seconds

[→ Full LED docs](leds.md)

---

## Adding a new subsystem

If you're adding hardware to the robot, follow this pattern:

1. Create a new class in `subsystems/` extending `SubsystemBase`
2. Instantiate it in `RobotContainer` alongside the others
3. Set a default command if it needs continuous behavior (e.g. a default idle state)
4. Bind any driver/operator inputs in `RobotContainer`'s `configureButtonBindings()` method
5. Add a documentation page here and link it in `mkdocs.yml`

!!! tip "Keep subsystems independent"
    Subsystems should never directly call methods on each other. If two subsystems need to coordinate, do it in a command or via a trigger in `RobotContainer`. This keeps each subsystem testable and prevents circular dependencies.