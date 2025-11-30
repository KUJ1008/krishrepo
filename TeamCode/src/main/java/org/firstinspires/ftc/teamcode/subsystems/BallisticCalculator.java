package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

/**
 * BallisticCalculator - Computes launch parameters for projectile motion
 *
 * This class performs physics-based calculations to determine optimal:
 * - Launch angle (degrees from horizontal)
 * - Launch velocity (inches per second)
 * - Motor power (0.0 to 1.0)
 *
 * Based on target distance and elevation using projectile motion equations.
 *
 * Constructor requires:
 * - minBallVelocity: Minimum ball velocity in inches per second
 * - maxBallVelocity: Maximum ball velocity in inches per second
 * - minLauncherPower: Minimum launcher power (0.0 to 1.0)
 * - maxLauncherPower: Maximum launcher power (0.0 to 1.0)
 */
@Config
public class BallisticCalculator {

    // ==================== CONFIGURATION PARAMETERS ====================

    // Physics Constants
    public static double GRAVITY = 386.4; // inches/s² (32.2 ft/s² * 12)

    // Heights and Offsets
    public static double APRIL_TAG_HEIGHT_ABOVE_GROUND = 30.0; // inches (measured)
    public static double TARGET_HEIGHT_OFFSET = 15.0; // inches above AprilTag
    public static double LAUNCHER_HEIGHT_ABOVE_GROUND = 12.0; // inches

    // Camera mounting
    public static double CAMERA_TILT_ANGLE_DEGREES = VisionSubsystem.PARAMS.CAMERA_TILT_ANGLE_DEGREES; // Camera tilted on ramp
    public static double CAMERA_TILT_ANGLE_RADIANS = VisionSubsystem.PARAMS.CAMERA_TILT_ANGLE_RADIANS;

    // Launcher mounting
    public static double LAUNCHER_RAMP_ANGLE_DEGREES = OuttakeSubsystem.PARAMS.LAUNCHER_RAMP_ANGLE_DEGREES; // Ball launches off 30° ramp
    public static double LAUNCHER_FORWARD_OFFSET = OuttakeSubsystem.PARAMS.LAUNCHER_FORWARD_OFFSET; // inches from camera
    public static double TARGET_HORIZONTAL_OFFSET = OuttakeSubsystem.PARAMS.TARGET_HORIZONTAL_OFFSET; // inches left/right

    // Launcher Velocity Characteristics
    private double maxBallVelocity; // inches/s at full power (uncalibrated)
    private double minBallVelocity; // inches/s at min power (uncalibrated)

    // Trajectory Configuration
    public static double ARCH_BOOST_DEGREES = 15.0; // Extra angle for parabolic trajectory
    // Power boost for energy losses
    public static double POWER_BOOST_PER_ARCH_DEGREE = 0.01; // Additional boost per degree of arch

    // Angle Constraints
    public static double MIN_LAUNCH_ANGLE_DEGREES = OuttakeSubsystem.PARAMS.MIN_LAUNCH_ANGLE_DEGREES; // Lowest angle
    public static double MAX_LAUNCH_ANGLE_DEGREES = OuttakeSubsystem.PARAMS.MAX_LAUNCH_ANGLE_DEGREES; // Highest angle

    // ==================== CALCULATED RESULTS ====================

    private double calculatedAngle = 0.0;
    private double targetDistance = 0.0;
    private double targetElevation = 0.0;
    private double requiredVelocity = 0.0;
    private double requiredVelocityWithoutBoost = 0.0;
    private boolean canHitTarget = false;

    // Debug values for telemetry
    private double angleRadians = 0.0;
    private double cosTheta = 0.0;
    private double numerator = 0.0;
    private double denominator = 0.0;

    // ==================== CONSTRUCTOR ====================

    /**
     * Create a BallisticCalculator with specified velocity parameters
     *
     * @param minBallVelocity Minimum ball velocity in inches per second (uncalibrated)
     * @param maxBallVelocity Maximum ball velocity in inches per second (uncalibrated)
     */
    public BallisticCalculator(double minBallVelocity, double maxBallVelocity) {
        this.minBallVelocity = minBallVelocity;
        this.maxBallVelocity = maxBallVelocity;
    }

    // ==================== CALCULATION METHODS ====================

    /**
     * Calculate optimal shooting parameters based on camera-frame distances
     *
     * @param cameraX Lateral distance in camera frame (X-axis, inches)
     * @param cameraY Forward distance in camera frame (Y-axis, inches)
     * @return true if target can be hit with current constraints
     */
    public boolean calculate(double cameraX, double cameraY) {
        double robotX = cameraX; // Lateral unchanged
        // Transform camera Y to horizontal distance (camera tilted)
        double cosAngle = Math.cos(CAMERA_TILT_ANGLE_RADIANS);
        double robotY = cameraY * cosAngle; // Horizontal distance to target

        // Determine arch boost based on distance
        double archBoostDegrees;

        if (robotY < 50.0) {
            archBoostDegrees = 33.0;      // highest arch for very close shots
        } else if (robotY < 75.0) {
            archBoostDegrees = 33.0;    // medium arch
        } else {
            archBoostDegrees = ARCH_BOOST_DEGREES;  // default
        }

        // Apply offsets
        double targetX = robotX + TARGET_HORIZONTAL_OFFSET;
        double targetY = robotY + LAUNCHER_FORWARD_OFFSET;

        // Calculate target elevation using known absolute heights
        double knownElevation = APRIL_TAG_HEIGHT_ABOVE_GROUND - LAUNCHER_HEIGHT_ABOVE_GROUND;
        double targetZ = knownElevation + TARGET_HEIGHT_OFFSET;

        // Calculate horizontal distance (forward Y distance primarily, with lateral X
        // offset)
        targetDistance = Math.sqrt(targetX * targetX + targetY * targetY);
        targetElevation = targetZ;

        // Calculate launch angle with arch boost
        // Shooting upward - use steep angle for high arc
        double elevationRatio = targetElevation / targetDistance;
        double baseAngle = CAMERA_TILT_ANGLE_DEGREES + elevationRatio * 15.0;  // nudge the angle up due to elevation ratio
        angleRadians = Math.toRadians(baseAngle + archBoostDegrees);

        // Calculate required velocity using projectile motion equation
        cosTheta = Math.cos(angleRadians);
        numerator = GRAVITY * targetDistance * targetDistance;
        denominator = 2.0 * cosTheta * cosTheta * (targetDistance * Math.tan(angleRadians) - targetElevation);

        if (denominator > 0) {
            requiredVelocity = Math.sqrt(numerator / denominator);
        } else {
            // Fallback formula
            requiredVelocity = Math.sqrt(targetDistance * GRAVITY / Math.sin(2.0 * angleRadians));
        }

        // Store velocity without boost before applying boost
        requiredVelocityWithoutBoost = requiredVelocity;

        // Apply arch boost to required velocity for high trajectory
        double velocityBoost = 1.0;
        if (archBoostDegrees > 0) {
            velocityBoost += (archBoostDegrees * POWER_BOOST_PER_ARCH_DEGREE);
        }
        requiredVelocity *= velocityBoost;

        // Check if velocity is achievable (using uncalibrated velocities)
        if (requiredVelocity < minBallVelocity || requiredVelocity > maxBallVelocity) {
            canHitTarget = false;
            requiredVelocity = Range.clip(requiredVelocity, minBallVelocity, maxBallVelocity);
        } else {
            canHitTarget = true;
        }

        // Convert angle to degrees and apply constraints
        calculatedAngle = Math.toDegrees(angleRadians);
        calculatedAngle = Range.clip(calculatedAngle, MIN_LAUNCH_ANGLE_DEGREES, MAX_LAUNCH_ANGLE_DEGREES);

        return canHitTarget;
    }

    // ==================== GETTER METHODS ====================

    public double getCalculatedAngle() {
        return calculatedAngle;
    }

    public double getTargetDistance() {
        return targetDistance;
    }

    public double getTargetElevation() {
        return targetElevation;
    }

    /**
     * Get the required velocity for the current target (includes arch boost)
     *
     * @return Required velocity in inches per second
     */
    public double getRequiredVelocity() {
        return requiredVelocity;
    }

    /**
     * Get the required velocity for the current target (without arch boost)
     *
     * @return Required velocity in inches per second (without boost)
     */
    public double getRequiredVelocityWithoutBoost() {
        return requiredVelocityWithoutBoost;
    }

    public boolean canHitTarget() {
        return canHitTarget;
    }

    // ==================== DEBUG GETTER METHODS ====================

    public double getAngleRadians() {
        return angleRadians;
    }

    public double getCosTheta() {
        return cosTheta;
    }

    public double getNumerator() {
        return numerator;
    }

    public double getDenominator() {
        return denominator;
    }

}