# Team XXXX Robot Documentation

Welcome to the programming docs for our FRC robot. This site is written and maintained by the programming subteam to help future members understand how the robot works, why it was built that way, and how to keep it running.

!!! tip "New to the codebase?"
    Start with [Setup & Deploy](getting-started/setup.md) to get your environment working, then read the [Drivetrain](subsystems/drivetrain.md) page — it's the foundation everything else builds on.

## What's documented here

| Section | What you'll find |
|---|---|
| **Getting Started** | How to clone, install tools, deploy to the robot, and run simulation |
| **Subsystems** | How each subsystem works, its state machine, key constants, and tuning tips |
| **Commands** | How commands are structured and bound to controls |

## Season

**2026 — Reefscape**

## Tech stack

- **Language:** Java (WPILib)
- **Drivetrain:** Swerve (SDS MK4i or similar)
- **Path planning:** PathPlanner
- **Vision:** PhotonVision (AprilTags, MegaTag2)
- **LEDs:** WPILib AddressableLED
- **Simulation:** AdvantageKit
