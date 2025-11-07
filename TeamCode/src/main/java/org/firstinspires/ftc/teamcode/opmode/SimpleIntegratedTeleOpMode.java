/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.opmode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.AlignmentController;
import org.firstinspires.ftc.teamcode.subsystems.BallisticCalculator;
import org.firstinspires.ftc.teamcode.subsystems.DataLogger;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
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
 * - Y Button: Emergency stop all mechanisms (toggle)
 * - Start/Options Button: Toggle between red and blue alliance AprilTag IDs
 *
 * SOFTWARE FLOW
 * ┌─────────────────────────────────────┐
 * │ INIT BUTTON PRESSED │
 * └──────────────┬──────────────────────┘
 * │
 * ↓
 * ┌─────────────────────────────────────┐
 * │ 1. Initialize (Set everything up) │
 * │ - Connect to motors │
 * │ - Setup camera │
 * │ - Prepare systems │
 * └──────────────┬──────────────────────┘
 * │
 * ↓
 * ┌─────────────────────────────────────┐
 * │ START BUTTON PRESSED │
 * └──────────────┬──────────────────────┘
 * │
 * ↓
 * ┌────────────────────────────┐
 * │ │
 * ↓ │
 * ┌─────────────────────────────────────┐ │
 * │ 2. Main Loop (Repeats forever) │ │
 * │ - Handle controls │ │
 * │ - Move robot │ │
 * │ - Update all subsystems │ │
 * │ - Update telemetry display │ │
 * └──────────────┬──────────────────────┘ │
 * │ │
 * └────────────────────────────┘ (Loops back! 20x per second)
 * │
 * ↓ (Press STOP to exit)
 * │
 * ┌─────────────────────────────────────┐
 * │ 3. Stop (When you press STOP) │
 * │ - Turn everything off safely │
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

    // ==================== DASHBOARD ====================

    private FtcDashboard dashboard;

    // ==================== CONFIGURATION ====================

    private static final double DRIVE_SPEED = 0.8;
    private static final double POWER_INCREMENT = 0.05;
    private static final double ANGLE_INCREMENT = 5.0;
    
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

    // Manual control values
    private double manualLauncherPower = 0.7;
    private double manualLaunchAngle = 45.0;

    // Launcher target latching while firing
    private boolean firingTargetLatched = false;
    private double latchedTargetVelocity = 0.0;
    private double latchedTargetAngle = 0.0;

    // Button edge detection
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevY = false;
    private boolean prevStart = false;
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
        telemetryDisplay.displayStartup(autoAimEnabled, drive, vision, intake, transfer, outtake, status, ballistics);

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

        // Configure DataLogger
        DataLogger.init();

        sleep(500); // Give hardware time to initialize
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
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentDpadRight = gamepad1.dpad_right;

        // Toggle auto-aim mode with A button
        if (currentA && !prevA) {
            autoAimEnabled = !autoAimEnabled;
        }

        // Toggle intake and conveyor with B button
        if (currentB && !prevB) {
            intakeConveyorToggle = !intakeConveyorToggle;
        }

        // Emergency stop with Y button (toggle)
        if (currentY && !prevY) {
            emergencyStop = !emergencyStop;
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
            if (status != null) {
                if (isRedAlliance) {
                    status.redAlliance();
                } else {
                    status.blueAlliance();
                }
            }
        }

        // Manual adjustments (only when auto-aim is disabled)
        if (!autoAimEnabled) {
            if (currentDpadUp && !prevDpadUp) {
                manualLaunchAngle += ANGLE_INCREMENT;
                manualLaunchAngle = Range.clip(manualLaunchAngle, 30.0, 66.0);
            }
            if (currentDpadDown && !prevDpadDown) {
                manualLaunchAngle -= ANGLE_INCREMENT;
                manualLaunchAngle = Range.clip(manualLaunchAngle, 30.0, 66.0);
            }
            if (currentDpadRight && !prevDpadRight) {
                manualLauncherPower += POWER_INCREMENT;
                manualLauncherPower = Range.clip(manualLauncherPower, 0.3, 1.0);
            }
            if (currentDpadLeft && !prevDpadLeft) {
                manualLauncherPower -= POWER_INCREMENT;
                manualLauncherPower = Range.clip(manualLauncherPower, 0.3, 1.0);
            }
        }

        // Update previous button states
        prevA = currentA;
        prevB = currentB;
        prevY = currentY;
        prevStart = currentStart;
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
            turn += turnCorrection / DRIVE_SPEED;
        } else {
            // Reset alignment subsystem when not active
            if (alignment != null) {
                alignment.reset();
            }
        }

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

        // Update vision
        if (vision != null) {
            vision.update();
        }

        // Update ballistics calculations if vision has target (skip when shooting to avoid vibrations affecting detection)
        if (vision != null && vision.hasTarget() && ballistics != null && !gamepad1.right_bumper) {
            // Get camera-frame coordinates from vision (X = lateral, Y = forward)
            double cameraX = vision.getTargetX();
            double cameraY = vision.getTargetY();
            ballistics.calculate(cameraX, cameraY);
        }

        // Update intake
        if (intake != null) {
            if (intakeConveyorToggle) {
                intake.start();
            } else {
                intake.stop();
            }
        }

        // Update transfer (conveyor)
        if (transfer != null) {
            if (intakeConveyorToggle) {
                transfer.forward();
            } else {
                // Use trigger control
                double forwardPower = gamepad1.right_trigger;
                double reversePower = gamepad1.left_trigger;
                transfer.setPower(forwardPower - reversePower);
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
            outtake.updateFiring(shouldFire, commandedVelocity);
        }

        // Update status light (skip when shooting to avoid frequent updates)
        if (status != null && !gamepad1.right_bumper) {
            if (emergencyStop) {
                status.error();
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

        telemetryDisplay.displayDriveStatus(DRIVE_SPEED, autoAlignEnabled, vision, autoAimEnabled,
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

        telemetryDisplay.displaySubsystemStatus(drive, vision, intake, transfer, outtake, status, ballistics);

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
        // Shutdown logging
        DataLogger.shutdown();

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
