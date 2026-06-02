# LEDs

The LED subsystem controls two **REV Blinkin** LED driver modules, which drive the robot's LED strips. It acts as a simple signal light system — different patterns communicate robot state to drivers and human players at a glance.

## Hardware

| Component | Details |
|---|---|
| LED drivers | 2x REV Blinkin |
| Interface | PWM (ports 1 and 2) |
| Control class | WPILib `Spark` (PWM motor controller) |

## How it works

The Blinkin takes a PWM signal in the range `-1.0` to `1.0`, where each value maps to a specific built-in pattern or solid color. All available patterns are defined in the `BlinkinPattern` enum in `Constants.BlinkinPatterns`, each with a corresponding `.value` field that gets sent to the Blinkin via `blinkin.set()`.

Both Blinkin modules always receive the same signal, so both LED strips show the same pattern at all times.

!!! note "Why PWM and not CAN?"
    The Blinkin only supports PWM control — there's no CAN version. This means it can't be configured or queried programmatically; you can only send it a target pattern value each loop.

## Patterns & what they mean

These are the states the LED system communicates. Drivers should learn to recognize these at a glance:

| Method | Pattern | Meaning |
|---|---|---|
| `setIdleBlue()` | Color Waves Ocean | Idle — Blue alliance |
| `setIdleRed()` | Color Waves Lava | Idle — Red alliance |
| `setAligned()` | Solid Green | Vision aligned to target, ready to shoot |
| `setShootingLong()` | Strobe Gold | Shooter spinning up for long-range shot |
| `setShootingShort()` | Beats Per Minute Forest | Shooter spinning up for short-range shot |
| `fillHopper()` | Strobe White | Prompt for human player to fill hopper |
| `setLowBattery()` | Fire Large | Battery voltage is low |
| `setEndgame()` | Sinelon Forest | Endgame / climb period active |

## Setting a pattern

All state changes go through `setPattern()`:

```java
ledSubsystem.setPattern(BlinkinPattern.GREEN);
```

The convenience methods (like `setAligned()` or `setLowBattery()`) are just wrappers around `setPattern()` for readability. You can add new ones by mapping any `BlinkinPattern` enum value to a method.

## Where LED state is set

LED patterns are driven by triggers in `RobotContainer`, not by the subsystem itself. The subsystem only knows how to display a pattern — the logic for *when* to show each one lives in the default command or trigger bindings. For example:

```java
// Low battery trigger
new Trigger(() -> RobotController.getBatteryVoltage() < 11.0)
    .onTrue(Commands.runOnce(() -> leds.setLowBattery()));

// Endgame countdown
new Trigger(() -> DriverStation.getMatchTime() < 30.0)
    .onTrue(Commands.runOnce(() -> leds.setEndgame()));
```

!!! tip "Idle color by alliance"
    The idle pattern (blue waves vs. red waves) should be set based on `DriverStation.getAlliance()` when the robot enables, so drivers always have a visual confirmation of which alliance the robot thinks it's on.

## Key constants

All pattern values live in `Constants.BlinkinPatterns.BlinkinPattern`. Each entry is a named enum constant with a `.value` field (a `double` in the PWM range). Refer to the REV Blinkin LED Driver User Manual for the full pattern-to-PWM mapping if you need to add new patterns.

## Known issues & future improvements

- [ ] Both Blinkins are hardcoded to PWM ports 1 and 2 — make sure these are free and not used by anything else in `RobotContainer`.
- [ ] Consider setting `ignoringDisable(true)` on the LED default command so patterns persist when the robot is disabled (e.g. to show alliance color in the pits).
- [ ] Priority handling isn't currently built in — if two triggers fire at the same time, whichever runs last wins. If LED conflicts become an issue, a priority queue or state machine would solve it.