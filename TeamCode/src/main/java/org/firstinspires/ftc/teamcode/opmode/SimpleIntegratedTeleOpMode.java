package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.AlignmentController;
import org.firstinspires.ftc.teamcode.subsystems.BallisticCalculator;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LiftSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.StatusSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * Simple Integrated TeleOp Mode with Auto-Aim and Manual Override
 * REFACTORED VERSION - Using modular subsystems
 *
 * This OpMode provides comprehensive robot control with:
 * - Ball Intake with continuous operation (AUTOMATIC)
 * - Ball Launcher with SWITCHABLE auto-aim or manual control
 * - Physics-based ballistics calculations (AUTO MODE)
 * - Manual angle and power adjustments (MANUAL MODE)
 * - Conveyor Belt with continuous operation (AUTOMATIC)
 * - Omni-directional drive
 *
 * ===== SINGLE GAMEPAD CONTROLS =====
 *
 * DRIVING:
 * - Left Stick: Drive (forward/back, strafe left/right)
 * - Right Stick X: Turn/rotate robot
 * - Left Bumper: Hold to auto-align with AprilTag (both AUTO-AIM and MANUAL
 * modes)
 *
 * BALL HANDLING:
 * - Left Trigger: Reverse conveyor servo (analog control, 0-100%)
 * - Right Trigger: Forward conveyor servo (analog control, 0-100%)
 * - Right Bumper: Hold to fire launcher continuously (auto-cycles ball pusher)
 *
 * SHOOTING MODES (TOGGLE WITH A BUTTON):
 *
 * AUTO-AIM MODE (Default):
 * - Point camera at AprilTag
 * - Hold LEFT BUMPER to align (turns to face target)
 * - System automatically calculates optimal trajectory
 * - Uses physics-based ballistics for angle and power
 * - Accounts for distance, elevation, and projectile motion
 * - High-arc trajectory (15° boost) for obstacle clearance
 * - Right bumper fires when aligned and locked on target
 * - D-Pad controls disabled in this mode
 *
 * MANUAL MODE:
 * - D-Pad Up/Down: Adjust launch angle (±5° per press)
 * - D-Pad Left/Right: Adjust launcher power (±5% per press)
 * - Left bumper: Hold to manually align with AprilTag (optional)
 * - Right bumper fires at current manual settings
 * - Full control over angle and power
 * - No AprilTag required
 *
 * BUTTONS:
 * - A Button: Toggle Auto-Aim / Manual mode
 * - B Button: Toggle intake and conveyor on/off (both at full speed)
 * - Right Bumper: Hold to continuously fire launcher (releases balls one by
 * one)
 * - Y Button: Toggle drive speed between normal and slow
 * - Start/Options Button: Toggle between red and blue alliance AprilTag IDs
 *
 * SOFTWARE FLOW
 * ┌─────────────────────────────────────┐
 * │ INIT BUTTON PRESSED                 │
 * └──────────────┬──────────────────────┘
 * │
 * ↓
 * ┌─────────────────────────────────────┐
 * │ 1. Initialize (Set everything up)   │
 * │ - Connect to motors                 │
 * │ - Setup camera                      │
 * │ - Prepare systems                   │
 * └──────────────┬──────────────────────┘
 *                │
 *                ↓
 * ┌─────────────────────────────────────┐
 * │ START BUTTON PRESSED                │
 * └──────────────┬──────────────────────┘
 *                │
 *                │
 * ┌─────────────────────────────────────┐ │
 * │ 2. Main Loop (Repeats forever) │    │
 * │ - Handle controls │                 │
 * │ - Move robot │                      │
 * │ - Update all subsystems │           │
 * │ - Update telemetry display │        │
 * └──────────────┬──────────────────────┘ │
 * ------------------------------
 * |(Loops back! 20x per second)|
 * └────────────────────────────┘
 *                │
 *                ↓
 *       (Press STOP to exit)
 *                │
 * ┌─────────────────────────────────────┐
 * │ 3. Stop (When you press STOP)       │
 * │ - Turn everything off safely        │
 * └─────────────────────────────────────┘
 *
 */
@TeleOp(name = "🎮 SimpleIntegratedTeleOpMode", group = "Competition")
//@Disabled
public class SimpleIntegratedTeleOpMode extends LinearOpMode {

    // ==================== SUBSYSTEMS ====================

    private VisionSubsystem vision;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private OuttakeSubsystem outtake;
    private StatusSubsystem status;
    private DriveSubsystem drive;
    private TelemetrySubsystem telemetryDisplay;
    private BallisticCalculator ballistics;
    private AlignmentController alignment;
    private LiftSubsystem lift;

    // ==================== DASHBOARD ====================

    private FtcDashboard dashboard;

    // ==================== CONFIGURATION ====================

    private static final double DRIVE_SPEED = 0.9;
    private static final double DRIVE_SPEED_SLOW = 0.3;
    private static final double POWER_INCREMENT = 0.05; // for launcher motors
    private static final double ANGLE_INCREMENT = 5.0;  // for the angle servo

    // AprilTag ID configuration for red and blue alliances
    // Typical FTC games use tags 1-3 for red and 4-6 for blue
    // Adjust these values based on your specific game's AprilTag layout
    private static final int RED_TAG_ID = 24;  // Red alliance tag ID (or -1 for any red tag)
    private static final int BLUE_TAG_ID = 20; // Blue alliance tag ID (or -1 for any blue tag)

    // ==================== STATE VARIABLES ====================

    // Mode control
    private boolean autoAimEnabled = true;
    private boolean autoAlignEnabled = false;
    private boolean emergencyStop = false;
    private boolean intakeConveyorToggle = false;
    private boolean isRedAlliance = true; // Start with red alliance
    private boolean isLiftEnabled = false;

    // Drive speed control
    private double currentDriveSpeed = DRIVE_SPEED; // Start with normal speed

    // Manual control values
    private double manualLauncherPower = 0.562;
    private double manualLaunchAngle = 48.0;

    // Launcher target latching while firing
    private boolean firingTargetLatched = false;
    private double latchedTargetVelocity = 0.0;
    private double latchedTargetAngle = 0.0;

    // Button edge detection
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevY = false;
    private boolean prevStart = false;
    private boolean prevBack = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;

    // Loop timing
    private long lastLoopTime = 0;
    private long loopInterval = 0;

    // ==================== MAIN OPMODE ====================

    @Override
    public void runOpMode() {
        // Initialize FTC Dashboard
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        // Initialize telemetry subsystem
        telemetryDisplay = new TelemetrySubsystem(telemetry);

        telemetryDisplay.addData("Status", "Initializing subsystems...");
        telemetryDisplay.update();

        // Initialize all subsystems
        initializeSubsystems();

        // Display startup information
        telemetryDisplay.displayStartup(autoAimEnabled, drive, vision, intake, transfer, outtake, status, lift, ballistics );

        // Wait for driver to press START
        waitForStart();

        // Stream camera to Dashboard
        if (vision != null && vision.isInitialized()) {
            dashboard.startCameraStream(vision.getVisionPortal(), 0);
        }

        telemetry.addData("Status", "Running!");
        telemetry.update();

        // Initialize loop timing
        lastLoopTime = System.nanoTime();

        // Main control loop
        while (opModeIsActive()) {
            // Calculate loop interval
            long currentTime = System.nanoTime();
            loopInterval = (currentTime - lastLoopTime) / 1000000; // Convert to milliseconds
            lastLoopTime = currentTime;

            // Handle all driver controls
            handleControls();

            // Update subsystems
            updateSubsystems();

            // Update telemetry
            updateTelemetryDisplay();

            sleep(20); // Small delay for system stability
        }

        // Cleanup when opmode ends
        cleanup();
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize all subsystems with configuration
     */
    private void initializeSubsystems() {
        // Create subsystem instances
        vision = new VisionSubsystem();
        intake = new IntakeSubsystem();
        transfer = new TransferSubsystem();
        outtake = new OuttakeSubsystem();
        status = new StatusSubsystem();
        drive = new DriveSubsystem();
        ballistics = new BallisticCalculator(outtake.getMinBallVelocityUncalibrated(), outtake.getMaxBallVelocityUncalibrated());
        alignment = new AlignmentController();
        lift = new LiftSubsystem();

        // Configure Drive
        drive.init(hardwareMap);

        // Configure Vision - start with red alliance
        vision.setDesiredTagId(isRedAlliance ? RED_TAG_ID : BLUE_TAG_ID);
        vision.init(hardwareMap);

        // Configure Intake
        intake.init(hardwareMap);

        // Configure Transfer
        transfer.init(hardwareMap);

        // Configure Outtake
        outtake.init(hardwareMap);
        outtake.setVisionSubsystem(vision);

        lift.init(hardwareMap);

        // Configure Status
        status.init(hardwareMap);
        if (status != null) {
            if (isRedAlliance) {
                status.redAlliance();
            } else {
                status.blueAlliance();
            }
        }

        // Configure Alignment
        alignment.init(hardwareMap);
    }

    // ==================== CONTROL HANDLING ====================

    /**
     * Handle all driver controls
     */
    private void handleControls() {
        // Get current button states
        boolean currentA = gamepad1.a;
        boolean currentB = gamepad1.b;
        boolean currentY = gamepad1.y;
        // Use options button for start/options button on gamepad
        // Note: Some gamepads use 'options', others might use 'start'
        // If 'options' doesn't work, try 'gamepad1.start' instead
        boolean currentStart = gamepad1.options;
        boolean currentBack = gamepad1.back;
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentDpadRight = gamepad1.dpad_right;


        // Toggle auto-aim mode with A button
        if (currentA && !prevA && !isLiftEnabled) {
            autoAimEnabled = !autoAimEnabled;
        }

        // Toggle intake and conveyor with B button
        if (currentB && !prevB && !isLiftEnabled) {
            intakeConveyorToggle = !intakeConveyorToggle;
        }

        // Toggle drive speed between normal and slow with Y button
        if (currentY && !prevY && !isLiftEnabled) {
            if (currentDriveSpeed == DRIVE_SPEED) {
                currentDriveSpeed = DRIVE_SPEED_SLOW;
            } else {
                currentDriveSpeed = DRIVE_SPEED;
            }
        }

        // Toggle between red and blue alliance AprilTag IDs with Start button
        if (currentStart && !prevStart) {
            isRedAlliance = !isRedAlliance;
            if (vision != null) {
                int newTagId = isRedAlliance ? RED_TAG_ID : BLUE_TAG_ID;
                vision.setDesiredTagId(newTagId);
                telemetry.addData("AprilTag Alliance", isRedAlliance ? "RED (Tag " + RED_TAG_ID + ")" : "BLUE (Tag " + BLUE_TAG_ID + ")");
                telemetry.update();
            }
            if (status != null && !isLiftEnabled) {
                if (isRedAlliance) {
                    status.redAlliance();
                } else {
                    status.blueAlliance();
                }
            }
        }

        if (currentBack && !prevBack) {
            isLiftEnabled = !isLiftEnabled;
        }
        if (lift != null && isLiftEnabled) {
            if (gamepad1.dpad_right && !lift.isLeftBusy()) {
                lift.moveLeftRelative(100, 1.0); // Moves left up
            }

            if (gamepad1.dpad_left && !lift.isLeftBusy()) {
                lift.moveLeftRelative(-100, 1.0); // Moves left down
            }

            if (gamepad1.b && !lift.isRightBusy()) {
                lift.moveRightRelative(100, 1.0); // Moves right up
            }

            if (gamepad1.x && !lift.isRightBusy()) {
                lift.moveRightRelative(-100, 1.0); // Moves right down
            }

            if (gamepad1.dpad_down && !lift.isBothBusy()) {
                lift.moveBothRelative(-100, 1.0); // Move both down slowly
            }

            if (gamepad1.dpad_up && !lift.isBothBusy()) {
                lift.moveBothRelative(100, 1.0); // Move both up slowly
            }

            if (gamepad1.a && !lift.isBothBusy()) {
                lift.moveBothRelative(-20000, 1.0); // Move both down slowly
            }

            if (gamepad1.y && !lift.isBothBusy()) {
                lift.moveBothRelative(20000, 1.0); // Move both up slowly
            }
        }

        // Manual adjustments (only when auto-aim is disabled)
        if (!autoAimEnabled) {
            if (currentDpadUp && !prevDpadUp) {
                manualLaunchAngle += ANGLE_INCREMENT;
                manualLaunchAngle = Range.clip(manualLaunchAngle, outtake.getMinLaunchAngleDegrees(), outtake.getMaxLaunchAngleDegrees());
            }
            if (currentDpadDown && !prevDpadDown) {
                manualLaunchAngle -= ANGLE_INCREMENT;
                manualLaunchAngle = Range.clip(manualLaunchAngle, outtake.getMinLaunchAngleDegrees(), outtake.getMaxLaunchAngleDegrees());
            }
            if (currentDpadRight && !prevDpadRight) { // close
                manualLaunchAngle = 62.45;
                manualLauncherPower = 0.38;
            }
            if (currentDpadLeft && !prevDpadLeft) { // far
                manualLaunchAngle = 49.86;
                manualLauncherPower = 0.5;
            }
        }

        // Update previous button states
        prevA = currentA;
        prevB = currentB;
        prevY = currentY;
        prevStart = currentStart;
        prevBack = currentBack;
        prevDpadUp = currentDpadUp;
        prevDpadDown = currentDpadDown;
        prevDpadLeft = currentDpadLeft;
        prevDpadRight = currentDpadRight;

        // Handle auto-alignment
        if (gamepad1.left_bumper && vision != null && vision.hasTarget()) {
            autoAlignEnabled = true;
        } else {
            autoAlignEnabled = false;
        }

        // Handle driving with auto-alignment
        handleDriving();
    }

    /**
     * Handle robot driving with optional auto-alignment
     */
    private void handleDriving() {
        if (drive == null || !drive.isInitialized())
            return;

        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        // Apply auto-alignment if enabled
        if (autoAlignEnabled && vision != null && alignment != null) {
            double bearingError = vision.getTargetBearing();

            // Use alignment subsystem to calculate turn correction
            double turnCorrection = alignment.calculate(bearingError, vision.hasTarget());

            // Apply correction (normalize since drive speed is already applied to turn)
            turn += turnCorrection / currentDriveSpeed;
        } else {
            // Reset alignment subsystem when not active
            if (alignment != null) {
                alignment.reset();
            }
        }

        // Apply current drive speed multiplier
        forward *= currentDriveSpeed;
        strafe *= currentDriveSpeed;
        turn *= currentDriveSpeed;

        // Drive the robot using subsystem
        drive.drive(forward, strafe, turn);
    }

    // ==================== SUBSYSTEM UPDATES ====================

    /**
     * Update all subsystems based on current state
     */
    private void updateSubsystems() {
        if (emergencyStop) {
            // Emergency stop - halt everything
            if (intake != null)
                intake.stop();
            if (transfer != null)
                transfer.stop();
            if (outtake != null)
                outtake.stop();
            if (status != null)
                status.error();
            return;
        }

        // Update vision - manages servo pause/resume when shooting is requested
        boolean servosShouldRun = true;
        boolean isShootingRequested = gamepad1.right_bumper;

        if (vision != null) {
            // Vision update returns whether servos should be running
            // Pass shooting state so vision can pause servos for clean detection
            // Temporal filtering will handle unstable detections from motion blur
            servosShouldRun = vision.update(false, isShootingRequested, intake, transfer);
        }

        // Update ballistics calculations if vision has target (skip when shooting to avoid vibrations affecting detection)
        if (vision != null && vision.hasTarget() && ballistics != null && !gamepad1.right_bumper) {
            // Get camera-frame coordinates from vision (X = lateral, Y = forward)
            double cameraX = vision.getTargetX();
            double cameraY = vision.getTargetY();
            ballistics.calculate(cameraX, cameraY);
        }

        // Update intake - respect vision's servo pause/resume control
        if (intake != null) {
            if (servosShouldRun && intakeConveyorToggle) {
                intake.start();
            } else {
                intake.stop();
            }
        }

        // Update transfer (conveyor) - respect vision's servo pause/resume control
        if (transfer != null) {
            if (servosShouldRun) {
                if (intakeConveyorToggle) {
                    transfer.forward();
                } else {
                    // Use trigger control
                    double forwardPower = gamepad1.right_trigger;
                    double reversePower = gamepad1.left_trigger;
                    transfer.setPower(forwardPower - reversePower);
                }
            } else {
                transfer.stop();
            }
        }

        // Update outtake (launcher)
        if (outtake != null) {
            // Determine target angle and velocity
            double targetAngle;
            double targetVelocity;

            if (autoAimEnabled && vision != null && vision.hasTarget() && ballistics != null
                    && ballistics.canHitTarget()) {
                // Use calculated values from ballistics
                targetAngle = ballistics.getCalculatedAngle();
                targetVelocity = ballistics.getRequiredVelocity();
            } else {
                // Use manual values - convert manual power to velocity
                targetAngle = manualLaunchAngle;
                targetVelocity = outtake.rpmToBallVelocity(manualLauncherPower * outtake.PARAMS.MOTOR_MAX_RPM);
            }

            boolean shouldFire = gamepad1.right_bumper;

            if (shouldFire && !firingTargetLatched) {
                // Latch the commanded values at the moment we start firing
                latchedTargetVelocity = targetVelocity;
                latchedTargetAngle = targetAngle;
                firingTargetLatched = true;
            } else if (!shouldFire) {
                // Update latch with latest values when not firing
                latchedTargetVelocity = targetVelocity;
                latchedTargetAngle = targetAngle;
                firingTargetLatched = false;
            }

            double commandedVelocity = firingTargetLatched ? latchedTargetVelocity : targetVelocity;

            // Set angle (skip when shooting to avoid vibrations affecting servo)
            if (!shouldFire) {
                outtake.setAngle(targetAngle);
            }

            // Handle firing with velocity-based control
            outtake.updateFiring(shouldFire, commandedVelocity, null);
        }

        // Update status light (skip when shooting to avoid frequent updates)
        if (status != null && !gamepad1.right_bumper) {
            if (emergencyStop) {
                status.error();
            } else if (isLiftEnabled) {
                status.liftEnable();
            } else if (autoAimEnabled && vision != null && vision.hasTarget() && ballistics != null
                    && ballistics.canHitTarget()) {
                status.readyToFire();
            } else if (vision != null && vision.hasTarget()) {
                status.targetDetected();
            } else if (!autoAimEnabled) {
                status.manualMode();
            } else {
                if (isRedAlliance) {
                    status.redAlliance();
                } else {
                    status.blueAlliance();
                }
            }
        }
    }

    // ==================== TELEMETRY ====================

    /**
     * Update telemetry display using telemetry subsystem
     */
    private void updateTelemetryDisplay() {
        if (telemetryDisplay == null || !telemetryDisplay.isInitialized())
            return;

        // Display all sections
        telemetryDisplay.displaySystemStatus(loopInterval, emergencyStop);

        telemetryDisplay.displayDriveStatus(currentDriveSpeed, autoAlignEnabled, vision, autoAimEnabled,
                alignment != null ? alignment.PARAMS.tolerance : 0,
                alignment != null ? alignment.PARAMS.deadband : 0);
        telemetryDisplay.displayBallHandling(intake, transfer, outtake, ballistics, intakeConveyorToggle);
        telemetryDisplay.displayShootingParameters(autoAimEnabled, ballistics, manualLaunchAngle,
                outtake.rpmToBallVelocity(manualLauncherPower * outtake.PARAMS.MOTOR_MAX_RPM), outtake, outtake.PARAMS.LAUNCHER_RAMP_ANGLE_DEGREES);
        telemetryDisplay.displayVisionStatus(vision);

        // Display current alliance selection
        telemetry.addData("🎯 AprilTag Alliance", isRedAlliance ?
            String.format("RED (Tag %d)", RED_TAG_ID) :
            String.format("BLUE (Tag %d)", BLUE_TAG_ID));

        // Display detailed alignment telemetry if active
        if (alignment != null && vision != null) {
            telemetryDisplay.displayAlignmentTelemetry(alignment, vision.getTargetBearing(), vision.hasTarget());
        }

        telemetryDisplay.displaySubsystemStatus(drive, vision, intake, transfer, outtake, status, ballistics, lift);

        telemetryDisplay.displayControls(autoAimEnabled);

        // Update display
        telemetryDisplay.update();
    }

    // ==================== CLEANUP ====================

    /**
     * Cleanup resources when opmode ends
     */
    private void cleanup() {
        // Stop all subsystems
        if (drive != null)
            drive.stop();
        if (intake != null)
            intake.stop();
        if (transfer != null)
            transfer.stop();
        if (outtake != null)
            outtake.stop();
        if (status != null)
            status.off();
        if (vision != null)
            vision.close();

        // Stop camera streaming
        if (dashboard != null) {
            dashboard.stopCameraStream();
        }

        // Display shutdown message
        if (telemetryDisplay != null) {
            telemetryDisplay.displayShutdown();
        }
    }
}
