# Intake

The intake is a **slapdown-style** mechanism that pivots down to collect game pieces from the floor and feeds them into the shooter. It has two independently controlled motors: one for the pivot and one for the rollers.

## Hardware

| Component | Details |
|---|---|
| Roller motor | NEO (SparkMax, CAN) |
| Pivot motor | NEO (SparkMax, CAN) |
| Pivot feedback | Built-in relative encoder on pivot SparkMax |
| Pivot control | MAXMotion position control (closed-loop on SparkMax) |

## How it works

The pivot motor rotates the entire intake assembly between a stowed position (up, inside the robot frame) and a deployed position (down, contacting the floor). Position control is handled entirely on the SparkMax using **MAXMotion**, which runs a smooth motion profile to the target setpoint without needing loop-by-loop commands from the RoboRIO.

Once deployed, the roller motor spins to pull game pieces in. When retracting, the rollers stop and the pivot returns to the stowed position.

## Pivot states

Pivot positions are defined as the `PivotState` enum in `Constants.IntakeConstants`. Each state has a `setpoint` value in encoder rotations:

```java
public enum PivotState {
      INTAKE_DOWN(IntakeConstants.INTAKE_DOWN),
      INTAKE_UP(IntakeConstants.INTAKE_UP),
      OSCILLATE1(IntakeConstants.OSCILLATE1);

      public final double setpoint;

      private PivotState(double setpoint) {
        this.setpoint = setpoint;
      }
    }

```

To move the pivot, call `setPivotState()` with the desired state:

```java
intakeSubsystem.setPivotState(PivotState.DEPLOYED);
```

This immediately commands the SparkMax closed-loop controller to drive to that position using MAXMotion. You don't need to call it repeatedly — set it once and the SparkMax handles the rest.

!!! warning "Encoder zeroing"
    The pivot encoder is a **relative encoder**, meaning it loses its position on power cycle. `resetEncoder()` sets the current position to zero and should be called when the intake is known to be in its stowed position (e.g. on robot enable). If this isn't done, the pivot may drive to the wrong position.

## Roller control

The roller motor is open-loop (percent output). Three methods cover all cases:

| Method | What it does |
|---|---|
| `runIntake()` | Spins rollers inward to collect game pieces |
| `reverseIntake()` | Spins rollers outward to eject |
| `stopIntake()` | Stops the rollers |

The intake power level is defined as `IntakeConstants.intakePower` in `Constants.java`.

## Motor configuration

Both motors are configured via `Configs.intakeSubsystem` with `ResetMode.kResetSafeParameters` and `PersistMode.kPersistParameters`, meaning the configuration is flashed to the SparkMax and will survive a power cycle. If you change PID or motion profile values, you need to redeploy code for them to take effect.

## SmartDashboard outputs

| Key | Description |
|---|---|
| `Pivot Encoder` | Current pivot encoder position in rotations |

## Key constants

All constants live in `Constants.IntakeConstants`:

| Constant | Purpose |
|---|---|
| `kIntakeCanID` | CAN ID for the roller motor |
| `kPivotCanID` | CAN ID for the pivot motor |
| `intakePower` | Roller speed (0.0 – 1.0) |
| `PivotState.INTAKE_UP` | Encoder setpoint for stowed position |
| `PivotState.INTAKE_DOWN` | Encoder setpoint for deployed position |

## Known issues & future improvements

- [ ] `currentState` tracking is currently unused (the SmartDashboard line is commented out). Re-enable once state display is needed for debugging.
- [ ] The pivot uses a relative encoder — if the robot is enabled with the intake not fully stowed, `resetEncoder()` will zero to the wrong position. Consider adding a limit switch or absolute encoder for a reliable home reference.
- [ ] Pivot MAXMotion tuning values (max velocity, max acceleration) live in `Configs.java` — make sure they're set conservatively enough to avoid stalling the pivot motor on deployment.