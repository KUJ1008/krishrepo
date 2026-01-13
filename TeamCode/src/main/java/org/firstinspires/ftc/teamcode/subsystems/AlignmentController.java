package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * AlignmentController - Handles automatic alignment using a PD controller
 *
 * This controller encapsulates the logic for automatically aligning the robot
 * with a target using a Proportional-Derivative (PD) control algorithm.
 *
 * FEATURES:
 * - PD controller for smooth, damped alignment
 * - Acceleration limiting for smoother motion
 * - Configurable deadband to prevent oscillation
 * - Minimum power threshold to overcome static friction
 * - AprilTag detection status integration
 * - Target loss detection with frame thresholding
 * - Tunable via FTC Dashboard (@Config)
 * - Reusable across TeleOp and Autonomous modes
 *
 * USAGE:
 * 1. Initialize with init(hardwareMap)
 * 2. Call calculate(bearingError, aprilTagDetected) each loop to get turn
 * correction
 * 3. Use isAligned(), isInDeadband(), and isTargetDetected() for status checks
 * 4. Call reset() when alignment is not active
 *
 * APRILTAG INTEGRATION:
 * - Pass AprilTag detection status to calculate() method
 * - Controller returns zero correction when no target is detected
 * - Uses frame thresholding to prevent false target loss from momentary
 * detection gaps
 * - All alignment status methods consider target detection status
 *
 * PD CONTROLLER EXPLANATION:
 * - P (Proportional): Responds to current error magnitude
 * - D (Derivative): Responds to rate of error change (prevents overshoot)
 * - Acceleration Limit: Prevents sudden changes in turn power
 * - Output: turnCorrection = accelLimit(clip((Kp * error) + (Kd * derivative)))
 *
 */
@Config
public class AlignmentController {

    // ==================== CONFIGURATION ====================

    public static class Params {
        /**
         * Proportional gain (Kp)
         * Higher values = stronger response to error
         * Too high = oscillation/overshoot
         * Too low = slow, weak response
         */
        public double kp = 0.008; // Increased from 0.002 for better responsiveness

        /**
         * Derivative gain (Kd)
         * Higher values = stronger damping (prevents overshoot)
         * Too high = sluggish response
         * Too low = oscillation
         */
        public double kd = 0.05; // Increased from 0.025 for better damping

        /**
         * Adaptive gain multiplier for large errors
         * When error > adaptiveThreshold, gain is multiplied by this factor
         * Helps converge faster when far from target
         */
        public double adaptiveGainMultiplier = 2.0;

        /**
         * Error threshold (degrees) for applying adaptive gain multiplier
         * Errors larger than this use higher proportional gain
         */
        public double adaptiveThreshold = 10.0;

        /**
         * Deadband threshold (degrees)
         * Within this range, no correction is applied
         * Prevents oscillation around target
         */
        public double deadband = 3.5; // Increased from 3.5 for more stability

        /**
         * Alignment tolerance (degrees)
         * Within this range, considered "aligned"
         * Used for status reporting
         */
        public double tolerance = 4.0; // Increased from 4.0 to match deadband

        /**
         * Maximum turn power
         * Limits output to prevent aggressive movement
         */
        public double maxTurnPower = 0.25;

        /**
         * Minimum turn power
         * Overcomes static friction
         * Below this, motors won't move
         */
        public double minTurnPower = 0.05;

        /**
         * Maximum acceleration (power units per second)
         * Limits how quickly the turn power can change
         * Provides smoother, more controlled movements
         */
        public double maxAcceleration = 2.0;

        /**
         * Maximum valid time delta (seconds)
         * Prevents derivative spikes from long pauses
         */
        public double maxDeltaTime = 0.5;

        /**
         * Minimum valid time delta (seconds)
         * Prevents divide-by-zero and noisy derivatives
         */
        public double minDeltaTime = 0.001;

        /**
         * Derivative filter coefficient (0.0 to 1.0)
         * Higher values = more filtering (smoother but slower response)
         * Lower values = less filtering (more responsive but noisier)
         */
        public double derivativeFilterAlpha = 0.7;

        /**
         * Maximum valid bearing error (degrees)
         * Errors beyond this are clamped to prevent instability from extreme values
         */
        public double maxBearingError = 90.0;
    }

    public static Params PARAMS = new Params();

    // ==================== STATE VARIABLES ====================

    private boolean initialized = false;

    // PD controller state
    private double lastError = 0.0;
    private long lastUpdateTime = 0;
    private double lastTurnCorrection = 0.0;
    private double filteredDerivative = 0.0; // For derivative filtering

    // Status tracking
    private boolean isActive = false;
    private int consecutiveAlignedFrames = 0;
    private static final int ALIGNED_FRAME_THRESHOLD = 3; // Must be aligned for 3+ frames

    // Detection status tracking
    private boolean targetDetected = true; // Assume target is available by default
    private int consecutiveNoDetectionFrames = 0;
    private static final int NO_DETECTION_FRAME_THRESHOLD = 5; // Must be no detection for 5+ frames to consider lost

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the alignment subsystem
     *
     * @param hardwareMap Hardware map
     */
    public void init(HardwareMap hardwareMap) {
        reset();
        initialized = true;
    }

    /**
     * Check if subsystem is initialized
     */
    public boolean isInitialized() {
        return initialized;
    }

    // ==================== CORE CONTROL ====================

    /**
     * Calculate turn correction using PD controller
     * Call this every loop iteration when alignment is needed
     *
     * @param bearingError     Current bearing error in degrees (+ = right, - =
     *                         left)
     * @param aprilTagDetected Whether an AprilTag is currently detected
     * @return Turn correction power (-MAX_TURN_POWER to +MAX_TURN_POWER)
     */
    public double calculate(double bearingError, boolean aprilTagDetected) {
        if (!initialized) {
            return 0.0;
        }

        // Input validation - clamp to reasonable range and check for invalid values
        if (Double.isNaN(bearingError) || Double.isInfinite(bearingError)) {
            return 0.0;
        }
        bearingError = Range.clip(bearingError, -PARAMS.maxBearingError, PARAMS.maxBearingError);

        // Update target detection status with frame thresholding
        updateTargetDetectionStatus(aprilTagDetected);

        // If no target detected, reset and return zero correction
        if (!targetDetected) {
            isActive = false;
            return 0.0;
        }

        isActive = true;
        long currentTime = System.nanoTime();

        // Check if within deadband - no correction needed
        if (Math.abs(bearingError) <= PARAMS.deadband) {
            // Update state but don't apply correction
            lastError = bearingError;
            lastUpdateTime = currentTime;
            lastTurnCorrection = 0.0;

            // Track consecutive aligned frames
            if (Math.abs(bearingError) <= PARAMS.tolerance) {
                consecutiveAlignedFrames++;
            }

            return 0.0;
        }

        // Outside deadband - calculate PD correction

        // Calculate time delta
        double deltaTime = (currentTime - lastUpdateTime) / 1e9; // Convert to seconds

        // Calculate derivative (rate of change of error) with filtering
        double derivative = 0.0;
        if (lastUpdateTime != 0 && deltaTime >= PARAMS.minDeltaTime && deltaTime <= PARAMS.maxDeltaTime) {
            // Positive derivative = error increasing, negative = error decreasing
            double rawDerivative = (bearingError - lastError) / deltaTime;

            // Apply exponential moving average filter to reduce noise
            filteredDerivative = (PARAMS.derivativeFilterAlpha * rawDerivative) +
                    ((1.0 - PARAMS.derivativeFilterAlpha) * filteredDerivative);
            derivative = filteredDerivative;
        }

        // Adaptive proportional gain - higher gain for larger errors
        double adaptiveKp = PARAMS.kp;
        if (Math.abs(bearingError) > PARAMS.adaptiveThreshold) {
            adaptiveKp *= PARAMS.adaptiveGainMultiplier;
        }

        // PD Controller Formula
        double pTerm = adaptiveKp * bearingError;
        double dTerm = PARAMS.kd * derivative;
        double rawCorrection = pTerm + dTerm;

        // Limit to maximum power (before acceleration limiting)
        rawCorrection = Range.clip(rawCorrection, -PARAMS.maxTurnPower, PARAMS.maxTurnPower);

        // Apply acceleration limiting for smoother motion
        double turnCorrection = rawCorrection;
        if (lastUpdateTime != 0 && deltaTime >= PARAMS.minDeltaTime && deltaTime <= PARAMS.maxDeltaTime) {
            // Calculate maximum allowed change based on time delta
            double maxDelta = PARAMS.maxAcceleration * deltaTime;

            // Limit the correction to not exceed max acceleration
            turnCorrection = Range.clip(
                    rawCorrection,
                    lastTurnCorrection - maxDelta,
                    lastTurnCorrection + maxDelta);
        }

        // Apply minimum threshold to overcome static friction
        // Only apply when clearly outside deadband to prevent jitter when very close to aligned
        if (Math.abs(turnCorrection) > 0 && 
            Math.abs(turnCorrection) < PARAMS.minTurnPower &&
            Math.abs(bearingError) > PARAMS.deadband * 1.5) {
            turnCorrection = Math.copySign(PARAMS.minTurnPower, turnCorrection);
        }

        // Update state for next iteration
        lastError = bearingError;
        lastUpdateTime = currentTime;
        lastTurnCorrection = turnCorrection;

        // Reset aligned frame counter when actively correcting
        consecutiveAlignedFrames = 0;

        return turnCorrection;
    }

    /**
     * Update target detection status with frame thresholding
     *
     * @param currentlyDetected Whether target is currently detected
     */
    private void updateTargetDetectionStatus(boolean currentlyDetected) {
        if (currentlyDetected) {
            targetDetected = true;
            consecutiveNoDetectionFrames = 0;
        } else {
            consecutiveNoDetectionFrames++;
            // Only consider target lost after multiple consecutive frames without detection
            if (consecutiveNoDetectionFrames >= NO_DETECTION_FRAME_THRESHOLD) {
                targetDetected = false;
            }
        }
    }

    /**
     * Reset the PD controller state
     * Call this when alignment is not active or when switching targets
     */
    public void reset() {
        lastError = 0.0;
        lastUpdateTime = 0;
        lastTurnCorrection = 0.0;
        filteredDerivative = 0.0; // Reset filtered derivative
        isActive = false;
        consecutiveAlignedFrames = 0;
        consecutiveNoDetectionFrames = 0;
        targetDetected = true; // Reset to assume target is available
    }

    // ==================== STATUS QUERIES ====================

    /**
     * Check if currently within alignment tolerance
     *
     * @param currentError Current bearing error in degrees
     * @return true if aligned within TOLERANCE and target is detected
     */
    public boolean isAligned(double currentError) {
        return targetDetected && Math.abs(currentError) <= PARAMS.tolerance;
    }

    /**
     * Check if currently within deadband (stable)
     *
     * @param currentError Current bearing error in degrees
     * @return true if within DEADBAND and target is detected
     */
    public boolean isInDeadband(double currentError) {
        return targetDetected && Math.abs(currentError) <= PARAMS.deadband;
    }

    /**
     * Check if alignment has been stable for multiple frames
     * Helps prevent false positives from momentary alignment
     *
     * @param currentError Current bearing error in degrees
     * @return true if stably aligned and target is detected
     */
    public boolean isStablyAligned(double currentError) {
        return targetDetected && isAligned(currentError) && consecutiveAlignedFrames >= ALIGNED_FRAME_THRESHOLD;
    }

    /**
     * Get the current alignment status as a descriptive string with current
     * detection status
     *
     * @param currentError     Current bearing error in degrees
     * @param aprilTagDetected Current AprilTag detection status
     * @return Status string for telemetry
     */
    public String getStatus(double currentError, boolean aprilTagDetected) {
        // Check current detection status first, before checking isActive
        if (!aprilTagDetected) {
            return "No Target Detected";
        }
        if (!isActive) {
            return "Inactive";
        }
        if (!targetDetected) {
            return "Target Lost";
        }
        if (isInDeadband(currentError)) {
            return "In Deadband (Stable)";
        }
        if (isAligned(currentError)) {
            return "Aligned";
        }
        return "Correcting";
    }

    /**
     * Check if the alignment system is currently active
     */
    public boolean isActive() {
        return isActive;
    }

    // ==================== GETTERS (for debugging) ====================

    /**
     * Get current turn correction (for debugging)
     */
    public double getLastTurnCorrection() {
        return lastTurnCorrection;
    }

    /**
     * Get last error value (for debugging)
     */
    public double getLastError() {
        return lastError;
    }

    /**
     * Get last update time (for debugging)
     */
    public long getLastUpdateTime() {
        return lastUpdateTime;
    }

    /**
     * Get filtered derivative value (for debugging)
     */
    public double getFilteredDerivative() {
        return filteredDerivative;
    }

    /**
     * Get configuration values for display
     */
    public String getConfigSummary() {
        return String.format(
                "PD(Kp=%.3f, Kd=%.3f, Adaptive=%.1fx@%.1f°) Accel=%.1f Deadband=±%.1f° Tolerance=±%.1f° Power[%.3f-%.3f] Filter=%.2f DetectionThreshold=%d",
                PARAMS.kp, PARAMS.kd, PARAMS.adaptiveGainMultiplier, PARAMS.adaptiveThreshold,
                PARAMS.maxAcceleration, PARAMS.deadband, PARAMS.tolerance, PARAMS.minTurnPower,
                PARAMS.maxTurnPower, PARAMS.derivativeFilterAlpha, NO_DETECTION_FRAME_THRESHOLD);
    }
}
