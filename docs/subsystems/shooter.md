# Shooter

The shooter is a **dual-flywheel** mechanism that launches game pieces at a fixed angle. It has four motors total — two flywheels that spin the game piece out, and two feeders that push the game piece from the indexer into the flywheels.

## Hardware

| Component | Details |
|---|---|
| Flywheel motors | 2x NEO (SparkMax, CAN) |
| Feeder motors | 2x NEO (SparkMax, CAN) — front and back |
| Flywheel feedback | Built-in relative encoders on each SparkMax |
| Flywheel control | MAXMotion velocity control (closed-loop on SparkMax) |
| Feeder control | MAXMotion velocity control + open-loop fallbacks |

## How it works

The two flywheels spin in opposite directions to grip and launch the game piece. `shooterMotor1` runs at a **negative** RPM and `shooterMotor2` runs at a **positive** RPM — this is intentional and reflects the physical mirroring of the two wheels.

The feeders push the game piece into the flywheels once they're up to speed. `frontFeeder` and `backFeeder` work together to stage and feed the game piece cleanly.

Velocity control runs on the SparkMax using MAXMotion, which ramps up to the target RPM smoothly without saturating the motor. The RoboRIO just sets the target and the SparkMax handles the rest.

## Shooter states

Shooter speeds are defined as the `ShooterState` enum in `Constants.ShooterConstants`. Each state has a `speedRpm` value:

| State | Description |
|---|---|
| `LONG_SHOT` | High RPM for long-range shots |
| `SHORT_SHOT` | Lower RPM for close-range shots |
| `VISION` | Dynamic RPM set at runtime by vision distance calculation |

To spin up to a state, call `setShooterState()`:

```java
shooterSubsystem.setShooterState(ShooterState.LONG_SHOT);
```

The VISION state is special — its RPM is updated dynamically by the vision system before shooting:

```java
shooterSubsystem.setVisionRPM(calculatedRPM); // clamps to shooterMaxVelo
shooterSubsystem.setShooterState(ShooterState.VISION);
```

!!! warning "setDesiredState() vs setShooterState()"
    There are two similar methods: `setDesiredState()` only updates the tracked state variable but **does not command the motors**. `setShooterState()` both updates the state and actually spins up the flywheels. Use `setShooterState()` when you want the robot to actually shoot.

## Feeder states

Feeder speeds are defined as the `FeederState` enum in `Constants.ShooterConstants`. Call `setFeederState()` to run feeders at a defined speed:

```java
shooterSubsystem.setFeederState(FeederState.FEED);
```

For most shooting sequences, `runFeeders()` is used directly instead of the state system — it runs the feeders at fixed open-loop values tuned for reliable feeding.

## Shooting sequence

A typical shoot command follows this order:

1. Call `setShooterState()` to spin up flywheels to target RPM
2. Wait until `shooterAtSpeed()` returns `true`
3. Call `runFeeders()` to push the game piece into the flywheels
4. After the shot, call `stopShooter()` and `stopFeeders()`

```java
// Example in a command
shooterSubsystem.setShooterState(ShooterState.LONG_SHOT);
// ... wait for shooterAtSpeed() ...
shooterSubsystem.runFeeders();
```

`shooterAtSpeed()` checks whether shooter 2's RPM is within `ShooterConstants.shooterAllowedErr` of the target. Shooter 2 is used as the reference because it runs in the positive direction, making the error math straightforward.

## Utility methods

| Method | What it does |
|---|---|
| `runShooters()` | Open-loop spin-up at `shooterPower` — used as a fallback |
| `reverseShooter()` | Spins both flywheels backward at 45% — for unjamming |
| `stopShooter()` | Commands both flywheels to 0 RPM via velocity PID |
| `runFeeders()` | Runs feeders at tuned open-loop values to feed a game piece |
| `reverseFeeders()` | Runs both feeders in reverse |
| `unjamFeeders()` | Runs feeders in unjam direction at reduced power |
| `outtake()` | Runs front feeder at low power to slowly spit out a game piece |
| `autoShoot(double rpm)` | Spins flywheels to a specific RPM and immediately runs feeders — used in auto |

## SmartDashboard outputs

| Key | Description |
|---|---|
| `Shooter 1 RPM` | Current velocity of flywheel 1 in RPM |
| `Shooter 2 RPM` | Current velocity of flywheel 2 in RPM |

## Key constants

All constants live in `Constants.ShooterConstants`:

| Constant | Purpose |
|---|---|
| `kShooter1CanID` / `kShooter2CanID` | CAN IDs for the flywheel motors |
| `kFrontFeederCanID` / `kBackFeederCanID` | CAN IDs for the feeder motors |
| `shooterPower` | Open-loop power for `runShooters()` fallback |
| `feederPower` | Base power for feeder open-loop methods |
| `shooterMaxVelo` | Max RPM cap used when clamping vision RPM |
| `shooterAllowedErr` | RPM error tolerance for `shooterAtSpeed()` |

## Known issues & future improvements

- [ ] Shooter state and feeder state SmartDashboard output lines are currently commented out in `periodic()` — re-enable for debugging when needed.
- [ ] `runShooters()`, `runShooter1()`, and `runShooter2()` are open-loop fallbacks with hardcoded values. These should be cleaned up or removed once the closed-loop system is fully trusted.
- [ ] `runFeeders()` uses a hardcoded `-0.55` for the front feeder rather than referencing `feederPower` — consider consolidating to avoid confusion.