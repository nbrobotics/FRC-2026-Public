# setShooterState

Sets the shooter to a target state and automatically runs the feeders once the flywheel has been at speed long enough to guarantee a consistent shot.

## Usage

```java
new setShooterState(m_shooter, ShooterConstants.ShooterState.LONG_SHOT)
```

This command is intended to be bound to a button hold — it spins up the flywheel, waits for it to stabilize, feeds the balls, and stops everything when the button is released.

## Behavior

The command runs through two phases:

1. **Spin-up** — calls `setShooterState()` on the subsystem to start the flywheel at the target RPM. The feeders do not run yet.
2. **Feed** — once `shooterAtSpeed()` returns true, a 1.75 second timer starts. When the timer expires, `runFeeders()` is called to push the note into the flywheel.

The timer exists to let the flywheel stabilize before feeding — hitting speed momentarily isn't enough, it needs to hold it.

```
initialize()
    └── setShooterState(targetState)
           │
execute() ──┤
           ├── [not at speed] → wait
           ├── [first time at speed] → start spinupTimer
           └── [timer >= 1.75s] → runFeeders()
                       │
end()  ────────────────┘
    └── stopShooter()
```

## Parameters

| Parameter | Type | Description |
|---|---|---|
| `m_shooter` | `ShooterSubsystem` | The shooter subsystem instance |
| `targetShooterState` | `ShooterConstants.ShooterState` | The desired shooter state (RPM + other config) |

## ShooterState enum

States are defined in `ShooterConstants`. Each state holds at minimum a `speedRpm` value used for the at-speed check. Add a row here for each state your robot uses:

| State | RPM | Use case |
|---|---|---|
| `LONG_SHOT` | — | Shooting into the hub from a long distance |
| `SHORT_SHOT` | — | Shooting into the hub from a short distance |
| `IDLE` | — | Flywheel stopped or at low speed |

!!! note
    Fill in the RPM values from `ShooterConstants` — they're the source.

## End behavior

When the command ends (button released or interrupted), `stopShooter()` is called immediately regardless of what phase the command was in. The feeders and flywheel both stop.

!!! warning
    If the button is released before the 1.75s timer completes, the balls will **not** be fed. The shooter stops mid-spinup. This is intentional — releasing the button cancels the shot.

## Tuning

The 1.75 second feed delay is hardcoded in `execute()`. If shots are inconsistent, this is the first thing to adjust. A shorter delay may cause the balls to catch on a flywheel that hasn't fully stabilized; a longer delay wastes time.

`shooterAtSpeed()` tolerance is defined in `ShooterSubsystem` — check there if the command seems to never reach the feed phase.

## Known issues & future improvements

- [ ] `setShooterState` doesn't follow Java class naming conventions — should be `SetShooterState` (capital S)
- [ ] The 1.75s delay should be moved to a constant in `ShooterConstants` so it can be tuned without touching command code
- [ ] Consider adding a SmartDashboard indicator for which phase the command is currently in