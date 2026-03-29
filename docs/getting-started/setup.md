# Setup & Deploy

This page walks you through getting the robot code running for the first time.

## Prerequisites

Install these tools before anything else:

- [WPILib](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html) — includes VS Code, Java, and all FRC libraries
- [NI Game Tools](https://www.ni.com/en/support/downloads/drivers/download.frc-game-tools.html?srsltid=AfmBOooDae8z9lLxjLfuZ3pLWXhCnJB2mpeJAO5AxaAbQFWX1H_nZT1h#581857) - for running the robot drive station
- [REV Hardware Client](https://docs.revrobotics.com/rev-hardware-client) — for configuring SPARK MAX/FLEX controllers
- [Git](https://git-scm.com/)

## Clone the repo

```bash
git clone https://github.com/your-org/your-robot-repo.git
cd your-robot-repo
```

Open the folder in WPILib VS Code (not regular VS Code — use the one installed by WPILib).

## Build

Press `Ctrl+Shift+P` → **WPILib: Build Robot Code**. Fix any errors before trying to deploy.

## Deploy to the robot

1. Connect to the robot's radio WiFi (or tether via USB)
2. Press `Ctrl+Shift+P` → **WPILib: Deploy Robot Code**
3. Open Driver Station and verify no errors in the DS log

!!! tip
    You can also deploy with the keyboard shortcut `Ctrl+Shift+B` if you've set it up, or by right-clicking `build.gradle` → **Deploy Robot Code**.
