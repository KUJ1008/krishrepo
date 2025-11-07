package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * TelemetrySubsystem - Manages telemetry display and formatting
 * 
 * Responsibilities:
 * - Display system status information
 * - Format telemetry for all subsystems
 * - Provide structured status updates
 * - Handle startup and shutdown messages
 * - Support debug and competition display modes
 */
public class TelemetrySubsystem {

    /**
     * Telemetry display modes
     */
    public enum TelemetryMode {
        DEBUG, // Show all detailed information
        COMPETITION // Show only essential information
    }

    // ==================== CONFIGURATION PARAMETERS ====================

    // Status indicators
    private static final String STATUS_ONLINE = "✓ Online";
    private static final String STATUS_OFFLINE = "✗ Offline";
    private static final String STATUS_YES = "✓ YES";
    private static final String STATUS_NO = "✗ NO";
    private static final String STATUS_ALIGNED = "✓";
    private static final String STATUS_NOT_ALIGNED = "↻";

    // Telemetry format strings
    private static final String FORMAT_PERCENTAGE = "%s (%.0f%%)";
    private static final String FORMAT_ANGLE = "%.2f°";
    private static final String FORMAT_DISTANCE = "%.1f inches";
    private static final String FORMAT_BEARING = "%.1f°";

    // ==================== REFERENCES ====================

    private Telemetry telemetry;
    private boolean isInitialized = false;
    private TelemetryMode mode = TelemetryMode.DEBUG; // Default to debug mode

    // ==================== CONSTRUCTOR ====================

    /**
     * Create a TelemetrySubsystem
     * 
     * @param telemetry The telemetry object to use
     */
    public TelemetrySubsystem(Telemetry telemetry) {
        this.telemetry = telemetry;
        this.isInitialized = (telemetry != null);
        this.mode = TelemetryMode.DEBUG; // Default to debug mode
    }

    /**
     * Create a TelemetrySubsystem with specified mode
     * 
     * @param telemetry The telemetry object to use
     * @param mode      The telemetry display mode
     */
    public TelemetrySubsystem(Telemetry telemetry, TelemetryMode mode) {
        this.telemetry = telemetry;
        this.isInitialized = (telemetry != null);
        this.mode = mode;
    }

    // ==================== MODE MANAGEMENT ====================

    /**
     * Set the telemetry display mode
     * 
     * @param mode The mode to set
     */
    public void setMode(TelemetryMode mode) {
        this.mode = mode;
    }

    /**
     * Get the current telemetry display mode
     * 
     * @return The current mode
     */
    public TelemetryMode getMode() {
        return mode;
    }

    /**
     * Check if currently in debug mode
     * 
     * @return true if in debug mode
     */
    public boolean isDebugMode() {
        return mode == TelemetryMode.DEBUG;
    }

    /**
     * Check if currently in competition mode
     * 
     * @return true if in competition mode
     */
    public boolean isCompetitionMode() {
        return mode == TelemetryMode.COMPETITION;
    }

    // ==================== DISPLAY METHODS ====================

    /**
     * Display startup information
     */
    public void displayStartup(boolean autoAimEnabled, DriveSubsystem drive, VisionSubsystem vision,
            IntakeSubsystem intake, TransferSubsystem transfer,
            OuttakeSubsystem outtake, StatusSubsystem status,
            BallisticCalculator ballistics) {
        if (!isInitialized)
            return;

        telemetry.clear();
        telemetry.addData("🎮", "Decode TeleOp - Modular Subsystems");

        if (isDebugMode()) {
            // Display subsystem status
            displaySubsystemStatus(drive, vision, intake, transfer, outtake, status, ballistics);

            // Display controls
            displayControls(autoAimEnabled);
        } else {
            // Competition mode - show only essential info
            displayCompetitionStartup(autoAimEnabled, drive, vision, outtake);
        }

        telemetry.update();
    }

    /**
     * Display system status header
     */
    public void displaySystemStatus(long loopInterval, boolean emergencyStop) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ SYSTEM STATUS ═══", "");

            // Loop timing
            double loopFrequency = loopInterval > 0 ? 1000.0 / loopInterval : 0;
            telemetry.addData("⏱️ Loop Time", "%d ms (%.1f Hz)", loopInterval, loopFrequency);
        }

        if (emergencyStop) {
            telemetry.addData("⚠️ EMERGENCY STOP", "ACTIVE - Press Y to resume");
            telemetry.addLine();
        }
    }

    /**
     * Display drive status
     */
    public void displayDriveStatus(double driveSpeed, boolean autoAlignEnabled,
            VisionSubsystem vision, boolean autoAimEnabled,
            double alignTolerance, double alignDeadband) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("🚗 Drive Mode", "Manual Control");
            telemetry.addData("Drive Speed", "%.0f%%", driveSpeed * 100);

            // Auto-alignment status - always show
            if (vision != null && vision.isInitialized()) {
                boolean hasTarget = vision.hasTarget();
                double bearingError = vision.getTargetBearing();
                boolean bearingAligned = Math.abs(bearingError) < alignTolerance;
                boolean inDeadband = Math.abs(bearingError) <= alignDeadband;

                String alignMode = autoAimEnabled ? "AUTO" : "MANUAL";
                String statusText = inDeadband ? "In Deadband" : "PD Correcting";
                telemetry.addData("🎯 Auto-Align", hasTarget ? String.format("ACTIVE (%s) - %s", alignMode, statusText)
                        : "WAITING - No AprilTag Detected");
                telemetry.addData("  Bearing Error",
                        hasTarget
                                ? String.format("%.1f° %s", bearingError,
                                        bearingAligned ? STATUS_ALIGNED : STATUS_NOT_ALIGNED)
                                : "");
                telemetry.addData("  Status", hasTarget && bearingAligned ? "✓ ALIGNED! Ready to shoot" : "");
            }

            telemetry.addLine();
        } else {
            // Competition mode - show only essential alignment info
            if (vision != null && vision.isInitialized()) {
                if (vision.hasTarget()) {
                    double bearingError = vision.getTargetBearing();
                    boolean bearingAligned = Math.abs(bearingError) < alignTolerance;
                    String statusIcon = bearingAligned ? "✓" : "↻";
                    telemetry.addData("🎯 Align", "%s %.1f°", statusIcon, bearingError);
                } else {
                    telemetry.addData("🎯 Align", "⭕ No Target");
                }
            } else {
                telemetry.addData("🎯 Align", "❌ Offline");
            }
        }
    }

    /**
     * Display ball handling subsystems status
     */
    public void displayBallHandling(IntakeSubsystem intake, TransferSubsystem transfer,
            OuttakeSubsystem outtake, BallisticCalculator ballistics,
            boolean intakeConveyorToggle) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ BALL HANDLING ═══", "");

            // Intake
            if (intake != null && intake.isInitialized()) {
                String control = intakeConveyorToggle ? "B-Toggle" : "Off";
                telemetry.addData(String.format("📥 Intake (%s)", control),
                        FORMAT_PERCENTAGE, intake.getStatus(), Math.abs(intake.getPower() * 100));
            } else {
                telemetry.addData("📥 Intake", "N/A - Not initialized");
            }

            // Transfer
            if (transfer != null && transfer.isInitialized()) {
                String control = intakeConveyorToggle ? "B-Toggle" : "RT/LT";
                telemetry.addData(String.format("🔄 Transfer (%s)", control),
                        FORMAT_PERCENTAGE, transfer.getStatus(), Math.abs(transfer.getPower() * 100));
            } else {
                telemetry.addData("🔄 Transfer", "N/A - Not initialized");
            }

            // Launcher
            if (outtake != null && outtake.isInitialized()) {
                boolean canHit = (ballistics != null && ballistics.canHitTarget());
                String launcherStatus = outtake.isFiring() ? "FIRING" : (canHit ? "READY (LOCKED)" : "SEARCHING");
                double currentVelocity = outtake.getCurrentBallVelocity();
                telemetry.addData("🚀 Launcher", "%s (%.1f in/s)", launcherStatus, currentVelocity);

                double leftRPM = outtake.getLeftRPM();
                double rightRPM = outtake.getRightRPM();
                double avgRPM = (leftRPM + rightRPM) / 2.0;
                double ballVelocity = outtake.rpmToBallVelocity(avgRPM);
                String speedIndicator = outtake.isAtVelocity(ballVelocity) ? STATUS_ALIGNED : "...";

                telemetry.addData("  Left Motor", "%.0f RPM (%.1f in/s) %s",
                        leftRPM, outtake.rpmToBallVelocity(leftRPM), speedIndicator);
                telemetry.addData("  Right Motor", "%.0f RPM (%.1f in/s) %s",
                        rightRPM, outtake.rpmToBallVelocity(rightRPM), speedIndicator);
                telemetry.addData("  Target", "%.0f RPM (%.1f in/s)",
                        outtake.getTargetRPM(), outtake.getTargetBallVelocity());
                telemetry.addData("  Ball Pusher", "%s", outtake.getPusherState());
                telemetry.addData("    Position", "%.3f", outtake.getBallPusherPosition());
                
                // Velocity with and without calibration factor
                double calibratedVelocity = outtake.getCurrentBallVelocity();
                double uncalibratedVelocity = outtake.getCurrentBallVelocityUncalibrated();
                telemetry.addData("  Velocity (Calibrated)", "%.1f in/s", calibratedVelocity);
                telemetry.addData("  Velocity (Raw)", "%.1f in/s", uncalibratedVelocity);
                telemetry.addData("  Calibration Factor", "%.3f", outtake.getVelocityCalibrationFactor());
            } else {
                telemetry.addData("🚀 Launcher", "N/A - Not initialized");
            }

            telemetry.addLine();
        } else {
            // Competition mode - show only essential launcher info
            if (outtake != null && outtake.isInitialized()) {
                boolean canHit = (ballistics != null && ballistics.canHitTarget());
                String launcherStatus = outtake.isFiring() ? "FIRING" : (canHit ? "READY" : "SEARCHING");
                double currentVelocity = outtake.getCurrentBallVelocity();
                telemetry.addData("🚀 Launcher", "%s (%.1f in/s)", launcherStatus, currentVelocity);
            }
        }
    }

    /**
     * Display shooting parameters
     */
    public void displayShootingParameters(boolean autoAimEnabled, BallisticCalculator ballistics,
            double manualAngle, double manualVelocity,
            OuttakeSubsystem outtake, double launcherRampAngle) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ SHOOTING PARAMETERS ═══", "");
            telemetry.addData("Active Mode", autoAimEnabled ? "AUTO-AIM" : "MANUAL");

            // Auto-aim values
            if (ballistics != null) {
                telemetry.addData("─── Auto-Aim Values ───", "");
                telemetry.addData("  Angle Limits", "%.1f°–%.1f°",
                        OuttakeSubsystem.PARAMS.MIN_LAUNCH_ANGLE_DEGREES,
                        OuttakeSubsystem.PARAMS.MAX_LAUNCH_ANGLE_DEGREES);
                telemetry.addData("  Calc. Angle (Clipped by Limits)", FORMAT_ANGLE, ballistics.getCalculatedAngle());
                telemetry.addData("  Req. Velocity (w/ boost)", "%.1f in/s", ballistics.getRequiredVelocity());
                telemetry.addData("  Req. Velocity (no boost)", "%.1f in/s", ballistics.getRequiredVelocityWithoutBoost());
                telemetry.addData("  Target Distance", "%.2f inches", ballistics.getTargetDistance());
                telemetry.addData("  Target Elevation Above Launcher", "%.2f inches", ballistics.getTargetElevation());
                telemetry.addData("  Can Hit Target", ballistics.canHitTarget() ? STATUS_YES : STATUS_NO);
                
                // Debug values
                telemetry.addData("─── Debug Values ───", "");
                telemetry.addData("  Angle (deg)", "%.2f", ballistics.getCalculatedAngle());
                telemetry.addData("  Angle (rad)", "%.4f", ballistics.getAngleRadians());
                telemetry.addData("  Cos(θ)", "%.4f", ballistics.getCosTheta());
                telemetry.addData("  Numerator", "%.2f", ballistics.getNumerator());
                telemetry.addData("  Denominator", "%.2f", ballistics.getDenominator());
            }

            // Manual values
            telemetry.addData("─── Manual Values ───", "");
            telemetry.addData("  Manual Angle", FORMAT_ANGLE, manualAngle);
            telemetry.addData("  Manual Velocity", "%.1f in/s", manualVelocity);

            if (outtake != null) {
                telemetry.addData("  Servo Position", "%.3f", outtake.getServoPosition());
                telemetry.addData("  Current Angle", FORMAT_ANGLE, outtake.getAngle());
            }

            // Active values
            double activeAngle = (autoAimEnabled && ballistics != null && ballistics.canHitTarget())
                    ? ballistics.getCalculatedAngle()
                    : manualAngle;
            double activeVelocity = (autoAimEnabled && ballistics != null && ballistics.canHitTarget())
                    ? ballistics.getRequiredVelocity()
                    : manualVelocity;
            telemetry.addData("─── Active Values ───", "");
            telemetry.addData("  Active Angle", FORMAT_ANGLE, activeAngle);
            telemetry.addData("  Active Velocity", "%.1f in/s", activeVelocity);
            telemetry.addData("  Ramp Relative", "%.2f° from %.0f° ramp",
                    activeAngle - launcherRampAngle, launcherRampAngle);

            telemetry.addLine();
        } else {
            // Competition mode - show only active shooting values
            double activeAngle = (autoAimEnabled && ballistics != null && ballistics.canHitTarget())
                    ? ballistics.getCalculatedAngle()
                    : manualAngle;
            double activeVelocity = (autoAimEnabled && ballistics != null && ballistics.canHitTarget())
                    ? ballistics.getRequiredVelocity()
                    : manualVelocity;

            String mode = autoAimEnabled ? "AUTO" : "MANUAL";
            telemetry.addData("🎯 Shoot", "%s %.1f° %.1f in/s", mode, activeAngle, activeVelocity);
        }
    }

    /**
     * Display AprilTag detection status
     */
    public void displayVisionStatus(VisionSubsystem vision) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ APRILTAG DETECTION ═══", "");

            if (vision != null && vision.isInitialized()) {
                if (vision.hasTarget()) {
                    telemetry.addData("🎯 AprilTag", "ID %d - %s", vision.getTargetId(), vision.getTargetName());
                    telemetry.addData("  X (Lateral)", FORMAT_DISTANCE, vision.getTargetX());
                    telemetry.addData("  Y (Forward)", FORMAT_DISTANCE, vision.getTargetY());
                    telemetry.addData("  Z (Vertical)", FORMAT_DISTANCE, vision.getTargetZ());
                    telemetry.addData("  Range", FORMAT_DISTANCE, vision.getTargetRange());
                    telemetry.addData("  Bearing", FORMAT_BEARING, vision.getTargetBearing());
                    telemetry.addData("  Elevation", FORMAT_BEARING, vision.getTargetElevation());
                    telemetry.addData("  Yaw", FORMAT_BEARING, vision.getTargetYaw());
                } else {
                    telemetry.addData("🎯 AprilTag", "No targets detected");
                }
            } else {
                telemetry.addData("🎯 AprilTag", "N/A - Not initialized");
            }

            telemetry.addLine();
        } else {
            // Competition mode - show only essential vision info
            if (vision != null && vision.isInitialized() && vision.hasTarget()) {
                telemetry.addData("🎯 Target", "ID %d %.1f°", vision.getTargetId(), vision.getTargetBearing());
            }
        }
    }

    /**
     * Display all subsystem status
     */
    public void displaySubsystemStatus(DriveSubsystem drive, VisionSubsystem vision,
            IntakeSubsystem intake, TransferSubsystem transfer,
            OuttakeSubsystem outtake, StatusSubsystem status,
            BallisticCalculator ballistics) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ SUBSYSTEM STATUS ═══", "");
            telemetry.addData("Drive", getStatus(drive));
            telemetry.addData("Vision", getStatus(vision));
            telemetry.addData("Intake", getStatus(intake));
            telemetry.addData("Transfer", getStatus(transfer));
            telemetry.addData("Outtake", getStatus(outtake));
            telemetry.addData("Status Light", getStatus(status));
            telemetry.addData("Ballistics", ballistics != null ? STATUS_ONLINE : STATUS_OFFLINE);
            telemetry.addData("Logging", getLoggingStatus());

            telemetry.addLine();
        }
        // Competition mode doesn't show subsystem status
    }

    /**
     * Display controls reminder
     */
    public void displayControls(boolean autoAimEnabled) {
        if (!isInitialized)
            return;

        if (isDebugMode()) {
            telemetry.addData("═══ CONTROLS ═══", "");
            telemetry.addData("Sticks", "L: Drive | R-X: Turn");
            telemetry.addData("Triggers", "RT: Transfer Forward | LT: Transfer Reverse");
            telemetry.addData("Buttons", "A: Toggle Auto/Manual | B: Toggle Intake+Transfer | Y: E-Stop");
            telemetry.addData("Fire", "RB: Continuous Fire | LB: Auto-Align");

            if (autoAimEnabled) {
                telemetry.addData("Auto-Aim Mode", "Auto ballistics with manual align");
                telemetry.addData("  Usage", "Point at AprilTag, HOLD LB to align");
                telemetry.addData("  Note", "D-Pad disabled | System auto-calculates");
            } else {
                telemetry.addData("Manual Mode", "LB: Manual Align | D-Pad: Adjust");
                telemetry.addData("  Adjust", "↑↓: Angle | ←→: Velocity");
                telemetry.addData("  Align", "HOLD LB to turn & face AprilTag");
            }
        }
        // Competition mode doesn't show controls
    }

    /**
     * Display shutdown message
     */
    public void displayShutdown() {
        if (!isInitialized)
            return;

        telemetry.addData("Status", "Shutdown complete");
        telemetry.update();
    }

    /**
     * Display competition mode startup (simplified)
     */
    private void displayCompetitionStartup(boolean autoAimEnabled, DriveSubsystem drive,
            VisionSubsystem vision, OuttakeSubsystem outtake) {
        if (!isInitialized)
            return;

        // Show only essential status
        if (drive != null && drive.isInitialized()) {
            telemetry.addData("Drive", "✓ Ready");
        }
        if (vision != null && vision.isInitialized()) {
            telemetry.addData("Vision", "✓ Ready");
        }
        if (outtake != null && outtake.isInitialized()) {
            telemetry.addData("Launcher", "✓ Ready");
        }

        String mode = autoAimEnabled ? "AUTO-AIM" : "MANUAL";
        telemetry.addData("Mode", mode);
    }

    /**
     * Update the telemetry display
     */
    public void update() {
        if (isInitialized) {
            telemetry.update();
        }
    }

    /**
     * Clear the telemetry display
     */
    public void clear() {
        if (isInitialized) {
            telemetry.clear();
        }
    }

    /**
     * Add a simple data line
     */
    public void addData(String caption, String format, Object... args) {
        if (isInitialized) {
            telemetry.addData(caption, format, args);
        }
    }

    /**
     * Add a line separator
     */
    public void addLine() {
        if (isInitialized) {
            telemetry.addLine();
        }
    }

    // ==================== HELPER METHODS ====================

    /**
     * Get status string for a subsystem
     */
    private String getStatus(Object subsystem) {
        if (subsystem == null)
            return STATUS_OFFLINE;

        try {
            // Use reflection to call isInitialized() if it exists
            java.lang.reflect.Method method = subsystem.getClass().getMethod("isInitialized");
            Boolean initialized = (Boolean) method.invoke(subsystem);
            return initialized ? STATUS_ONLINE : STATUS_OFFLINE;
        } catch (Exception e) {
            return STATUS_OFFLINE;
        }
    }

    /**
     * Get status string for DataLogger with additional details
     */
    private String getLoggingStatus() {
        try {
            boolean connected = DataLogger.isConnected();
            boolean enabled = DataLogger.isLoggingEnabled();
            
            if (connected && enabled) {
                return STATUS_ONLINE;
            } else if (connected && !enabled) {
                return "✓ Connected (Disabled)";
            } else {
                return "✗ Disconnected";
            }
        } catch (Exception ignored) {
            return STATUS_OFFLINE;
        }
    }

    /**
     * Display detailed alignment telemetry
     * 
     * @param alignmentController The alignment controller instance
     * @param currentError        Current bearing error in degrees
     * @param aprilTagDetected    Current AprilTag detection status
     */
    public void displayAlignmentTelemetry(AlignmentController alignmentController, double currentError,
            boolean aprilTagDetected) {
        if (!isInitialized || alignmentController == null)
            return;

        if (isDebugMode()) {
            telemetry.addData("─── Alignment (PD Controller) ───", "");
            telemetry.addData("  Active", alignmentController.isActive() ? "YES" : "NO");
            telemetry.addData("  Status", alignmentController.getStatus(currentError, aprilTagDetected));
            telemetry.addData("  Bearing Error", "%.2f° %s", currentError,
                    alignmentController.isAligned(currentError) ? "✓" : "↻");

            // if (alignmentController.isActive() &&
            // !alignmentController.isInDeadband(currentError)) {
            // Calculate and display PD terms
            double deltaTime = alignmentController.getLastUpdateTime() > 0
                    ? (System.nanoTime() - alignmentController.getLastUpdateTime()) / 1e9
                    : 0;
            double derivative = (deltaTime >= 0.001 && deltaTime <= 0.5)
                    ? (currentError - alignmentController.getLastError()) / deltaTime
                    : 0;

            double pTerm = 0.012 * currentError; // KP constant
            double dTerm = 0.025 * derivative; // KD constant
            double rawCorrection = pTerm + dTerm;

            telemetry.addData("  P Term", "%.3f (Kp=%.3f)", pTerm, 0.012);
            telemetry.addData("  D Term", "%.3f (Kd=%.3f)", dTerm, 0.025);
            telemetry.addData("  Derivative", "%.1f °/s", derivative);
            telemetry.addData("  Raw Output", "%.3f", Range.clip(rawCorrection, -0.25, 0.25));
            telemetry.addData("  Turn Correction", "%.3f %s", alignmentController.getLastTurnCorrection(),
                    Math.abs(rawCorrection - alignmentController.getLastTurnCorrection()) > 0.001 ? "(limited)" : "");
            // }

            telemetry.addData("  Config", "Deadband=±%.1f°, Tolerance=±%.1f°", 3.5, 4.0);
            telemetry.addData("  Limits", "Correction[%.3f-%.3f], Accel=%.1f/s", 0.05, 0.25, 2.0);
        }
        telemetry.addLine();

        // Competition mode doesn't show detailed alignment telemetry
    }

    /**
     * Check if telemetry subsystem is initialized
     */
    public boolean isInitialized() {
        return isInitialized;
    }
}
