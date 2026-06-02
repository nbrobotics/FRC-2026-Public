# Setup & Deploy

This page walks you through getting the robot code running for the first time.

## Prerequisites

Install these tools before anything else:

- [WPILib](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html) — includes VS Code, Java, and all FRC libraries. **Use the WPILib-bundled VS Code, not a separately installed one.**
- [NI Game Tools](https://www.ni.com/en/support/downloads/drivers/download.frc-game-tools.html) — required to run the Driver Station
- [REV Hardware Client](https://docs.revrobotics.com/rev-hardware-client) — for configuring SPARK MAX controllers
- [Phoenix Tuner X](https://apps.microsoft.com/detail/9NVV4PWDW27Z) — for configuring the CTRE Pigeon 2 gyro
- [PathPlanner](https://pathplanner.dev/home.html) — for viewing and editing autonomous paths
- [AdvantageScope](https://github.com/Mechanical-Advantage/AdvantageScope/releases) — for log playback and robot visualization
- [Git](https://git-scm.com/)

## Clone the repo

```bash
git clone https://github.com/nbrobotics/FRC-2026-Public.git
cd FRC-2026-Public/compCode2026
```

Open the `compCode2026` folder in WPILib VS Code (`File → Open Folder`).

## Build

Press `Ctrl+Shift+P` → **WPILib: Build Robot Code**. Fix any errors before trying to deploy.

!!! warning "Vendor dependencies"
    If the build fails with missing library errors, run `Ctrl+Shift+P` → **WPILib: Manage Vendor Libraries → Install new libraries (online)** and make sure REVLib, Phoenix 6, PathPlanner, and AdvantageKit are all installed. Their versions are pinned in `vendordeps/` — don't update them mid-season without testing.

## Deploy to the robot

1. Connect to the robot's radio WiFi (`8767_`) or tether directly via USB-B
2. Press `Ctrl+Shift+P` → **WPILib: Deploy Robot Code**
3. Open Driver Station and verify the robot is enabled with no errors in the DS log

!!! tip
    If deploy hangs or times out, make sure the roboRIO is fully booted (the status light stops rapid-blinking) before trying again.

## First-time hardware setup

Before running the robot for the first time on new hardware, verify these with the respective tools:

**Phoenix Tuner X**
- Confirm the Pigeon 2 is visible on the CAN bus and assigned CAN ID matches `DriveConstants.kGyroCanID`

**REV Hardware Client**
- Confirm all SPARK MAX controllers are visible and CAN IDs match the values in `Constants.java`
- Flash firmware if any controllers are out of date

**PathPlanner**
- Open PathPlanner and load the project from `compCode2026/src/main/deploy/pathplanner/`
- Verify the robot config (weight, wheelbase, max speed) matches `Constants.DriveConstants`

!!! danger "CAN ID conflicts"
    If two devices share the same CAN ID, both will behave unpredictably. Before first power-on with new hardware, connect each device one at a time and assign IDs using the appropriate tool before connecting everything together.

## Useful shortcuts

| Action | Shortcut |
|---|---|
| Build robot code | `Ctrl+Shift+P` → WPILib: Build Robot Code |
| Deploy robot code | `Ctrl+Shift+P` → WPILib: Deploy Robot Code |
| Simulate robot code | `Ctrl+Shift+P` → WPILib: Simulate Robot Code |
| Open WPILib command palette | `Ctrl+Shift+P` → type `WPILib` |
