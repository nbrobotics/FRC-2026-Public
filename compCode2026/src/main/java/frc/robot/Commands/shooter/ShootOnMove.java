// Copyright (c) 2025 FRC 5712
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.Commands.shooter;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.shooter.ShooterSubsystem;
import frc.robot.subsystems.vision.Vision;
import java.util.function.DoubleSupplier;

/**
 * A command that enables shooting on the move using vision targeting.
 *
 * <p>This command:
 * <ul>
 *   <li>Continuously updates flywheel RPM based on distance to the target
 *   <li>Uses a PID controller to rotate the robot toward the target (with
 *       moving-robot yaw compensation)
 *   <li>Uses a second PID controller to keep the robot between
 *       {@value #MIN_DISTANCE_M}m and {@value #MAX_DISTANCE_M}m from the
 *       target by nudging the driver's requested X translation
 *   <li>Passes the driver's Y (strafe) translation through unmodified so the
 *       robot can still move laterally during the shot
 * </ul>
 *
 * <p>The command never finishes on its own — bind it to a held button and
 * release to stop shooting.
 */
public class ShootOnMove extends Command {

  // ── Range enforcement ────────────────────────────────────────────────────
  private static final double MIN_DISTANCE_M = 1.5;
  private static final double MAX_DISTANCE_M = 3.5;

  /** Ideal standoff — the distance PID drives toward when out of band. */
  private static final double TARGET_DISTANCE_M = (MIN_DISTANCE_M + MAX_DISTANCE_M) / 2.0; // 2.5 m

  // ── Shooter physics constants (must match Vision.calculateShooterRPM) ───
  private static final double G               = 9.81;
  private static final double LAUNCH_ANGLE_RAD = Math.toRadians(75.0);
  private static final double WHEEL_RADIUS_M  = 0.0508;
  private static final double HEIGHT_DELTA_M  = 1.3335;
  private static final double EFFICIENCY      = 0.367;

  // ── PID gains — tune these on the robot ─────────────────────────────────
  /**
   * Yaw PID: input = yaw error (radians), output = rotational speed (rad/s).
   * Start with a small kP and increase until the robot snaps to target
   * without oscillating.
   */
  private static final double YAW_KP = 4;
  private static final double YAW_KI = 0.0075;
  private static final double YAW_KD = 0.15;

  /**
   * Distance PID: input = signed distance error (meters), output = forward
   * speed (m/s). Positive output = move toward target.
   */
  private static final double DIST_KP = 1.5;
  private static final double DIST_KI = 0.0;
  private static final double DIST_KD = 0.05;

  // ── Output clamps ────────────────────────────────────────────────────────
  private static final double MAX_ROT_SPEED_RAD_S  = 4.0;  // rad/s
  private static final double MAX_DIST_SPEED_M_S   = 2.0;  // m/s — max correction nudge
  private static final double MAX_RPM              = 6000.0;
  private static final double MIN_RPM              = 1000.0;

  // ── Subsystems & suppliers ───────────────────────────────────────────────
  private final DriveSubsystem    drive;
  private final ShooterSubsystem  shooter;
  private final Vision         vision;

  /**
   * Driver translation suppliers (field-relative).
   * xSupplier  = forward/backward  [-1, 1]
   * ySupplier  = left/right strafe [-1, 1]
   * These should already be scaled to m/s by your drive subsystem's max speed,
   * or pass raw joystick values if your drive() method expects [-1, 1].
   */
  private final DoubleSupplier xSupplier;
  private final DoubleSupplier ySupplier;

  // ── Controllers ─────────────────────────────────────────────────────────
  private final PIDController yawPID;
  private final PIDController distancePID;

  /**
   * Creates a new ShootOnMove command.
   *
   * @param drive     The swerve drive subsystem
   * @param shooter   The shooter subsystem
   * @param vision    The vision subsystem
   * @param xSupplier Driver forward/backward input supplier [-1, 1]
   * @param ySupplier Driver strafe input supplier [-1, 1]
   */
  public ShootOnMove(
      DriveSubsystem drive,
      ShooterSubsystem shooter,
      Vision vision,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier) {

    this.drive     = drive;
    this.shooter   = shooter;
    this.vision    = vision;
    this.xSupplier = xSupplier;
    this.ySupplier = ySupplier;

    yawPID = new PIDController(YAW_KP, YAW_KI, YAW_KD);
    yawPID.enableContinuousInput(-Math.PI, Math.PI); // wrap-around safe
    yawPID.setSetpoint(0.0);
    yawPID.setTolerance(Math.toRadians(2));         // 1.5° dead zone

    distancePID = new PIDController(DIST_KP, DIST_KI, DIST_KD);
    distancePID.setSetpoint(TARGET_DISTANCE_M);
    distancePID.setTolerance(0.05);                   // 5 cm dead zone

    addRequirements(drive, shooter);
    // Vision is read-only; do NOT add it as a requirement
  }

  @Override
  public void initialize() {
    yawPID.reset();
    distancePID.reset();
  }

  @Override
  public void execute() {
    // ── 1. Read vision data ──────────────────────────────────────────────
    var distOpt = vision.getDistanceToTargetMeters();
    var yawOpt  = vision.getTargetYawErrorRadians();

    boolean hasTarget = distOpt.isPresent() && yawOpt.isPresent();

    // ── 2. Compute RPM ───────────────────────────────────────────────────
    if (hasTarget) {
      double distance = distOpt.getAsDouble();
      double rpm      = calculateShooterRPM(distance);
      shooter.setRPM(rpm);
      SmartDashboard.putNumber("ShootOnMove/TargetRPM", rpm);
      SmartDashboard.putNumber("ShootOnMove/Distance_m", distance);
    }

    // ── 3. Compute rotation output ───────────────────────────────────────
    double rotOutput = 0.0;
    if (hasTarget) {
      double yawError = yawOpt.getAsDouble();

      // Moving-robot compensation: account for how much the robot will move
      // during the projectile's flight time so the shot leads correctly.
      double distance    = distOpt.getAsDouble();
      double flightTime  = estimateFlightTime(distance);
      // Use actual measured chassis speeds for accurate lead angle
      ChassisSpeeds robotSpeeds  = drive.getRobotRelativeSpeeds();
      double lateralVelocity     = robotSpeeds.vyMetersPerSecond;
      double leadAngle           = Math.atan2(lateralVelocity * flightTime, distance);

      double compensatedError = yawError - leadAngle;

       rotOutput = MathUtil.clamp(
          yawPID.calculate(compensatedError),
          -MAX_ROT_SPEED_RAD_S,
          MAX_ROT_SPEED_RAD_S);

      SmartDashboard.putNumber("ShootOnMove/YawError_deg",   Math.toDegrees(yawError));
      SmartDashboard.putNumber("ShootOnMove/LeadAngle_deg",  Math.toDegrees(leadAngle));
      SmartDashboard.putBoolean("ShootOnMove/AtYaw",         yawPID.atSetpoint());
    }

    // ── 4. Compute distance-keeping output ───────────────────────────────
    double xOutput = xSupplier.getAsDouble();

    if (hasTarget) {
      double distance = distOpt.getAsDouble();

      // Only correct if outside the allowed band
      if (distance < MIN_DISTANCE_M || distance > MAX_DISTANCE_M) {
        // Negative error = too close → back away (negative x = backward)
        // Positive error = too far  → drive forward
        double distCorrection = MathUtil.clamp(
            distancePID.calculate(distance),
            -MAX_DIST_SPEED_M_S,
            MAX_DIST_SPEED_M_S);

        // Blend driver input with correction — correction takes priority
        // when well outside the band, driver input dominates near the edge.
        double bandError = Math.abs(distance - TARGET_DISTANCE_M)
            / ((MAX_DISTANCE_M - MIN_DISTANCE_M) / 2.0);
        double correctionWeight = MathUtil.clamp(bandError, 0.0, 1.0);

        xOutput = MathUtil.interpolate(xOutput, distCorrection, correctionWeight);
      }

      SmartDashboard.putNumber("ShootOnMove/DistanceError_m", distance - TARGET_DISTANCE_M);
      SmartDashboard.putBoolean("ShootOnMove/InRange",
          distance >= MIN_DISTANCE_M && distance <= MAX_DISTANCE_M);
    }

    // ── 5. Command the drivetrain ────────────────────────────────────────
    drive.drive(xOutput, ySupplier.getAsDouble(), rotOutput, true);

    // ── 6. Fire if ready ─────────────────────────────────────────────────
    double targetRPM = hasTarget ? calculateShooterRPM(distOpt.getAsDouble()) : 0.0;
    boolean readyToShoot = hasTarget
        && shooter.shooterAtSpeed(targetRPM)
        && yawPID.atSetpoint()
        && distOpt.getAsDouble() >= MIN_DISTANCE_M
        && distOpt.getAsDouble() <= MAX_DISTANCE_M;

    SmartDashboard.putBoolean("ShootOnMove/ReadyToShoot", readyToShoot);

    if (readyToShoot) {
      shooter.runFeeders();
    }
  }

  @Override
  public void end(boolean interrupted) {
    // Stop the drivetrain rotation correction and spin down the shooter
    drive.drive(0.0, 0.0, 0.0, true);
    shooter.setRPM(0.0);
    shooter.stopFeeders();
    SmartDashboard.putBoolean("ShootOnMove/ReadyToShoot", false);
  }

  @Override
  public boolean isFinished() {
    // Hold the button to keep shooting; releasing ends the command
    return false;
  }

  // ── Helpers ──────────────────────────────────────────────────────────────

  /**
   * Calculates required flywheel RPM for a given horizontal distance using
   * projectile motion physics. Mirrors the formula in Vision.java.
   *
   * @param distanceMeters Horizontal distance to target (meters)
   * @return Clamped flywheel RPM
   */
  private static double calculateShooterRPM(double distanceMeters) {
    double d = MathUtil.clamp(distanceMeters, 0.1, 5.0);

    double tanTheta   = Math.tan(LAUNCH_ANGLE_RAD);
    double cosTheta   = Math.cos(LAUNCH_ANGLE_RAD);
    double denominator = 2.0 * cosTheta * cosTheta * (d * tanTheta - HEIGHT_DELTA_M);

    if (denominator <= 0) return MIN_RPM;

    double v   = Math.sqrt((G * d * d) / denominator);
    double rpm = (v / EFFICIENCY) / (2.0 * Math.PI * WHEEL_RADIUS_M) * 60.0;

    return MathUtil.clamp(rpm, MIN_RPM, MAX_RPM);
  }

  /**
   * Estimates projectile flight time to the target for lead-angle compensation.
   * Uses the horizontal component of the launch velocity.
   *
   * @param distanceMeters Horizontal distance to target (meters)
   * @return Estimated flight time in seconds
   */
  private static double estimateFlightTime(double distanceMeters) {
    double d = MathUtil.clamp(distanceMeters, 0.1, 5.0);

    double tanTheta    = Math.tan(LAUNCH_ANGLE_RAD);
    double cosTheta    = Math.cos(LAUNCH_ANGLE_RAD);
    double denominator = 2.0 * cosTheta * cosTheta * (d * tanTheta - HEIGHT_DELTA_M);

    if (denominator <= 0) return 0.3; // fallback

    double v            = Math.sqrt((G * d * d) / denominator) * EFFICIENCY;
    double vHorizontal  = v * cosTheta;

    return d / vHorizontal;
  }
}