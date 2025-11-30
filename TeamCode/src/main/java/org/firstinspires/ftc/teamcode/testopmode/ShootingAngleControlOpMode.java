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
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Shooting Angle Control OpMode
 * 
 * This OpMode provides precise control over a servo motor that rotates a gear
 * to adjust the shooting angle of the ball launcher. The servo can be controlled
 * with both manual positioning and preset angle positions.
 * 
 * ===== CONTROLS =====
 * 
 * MANUAL CONTROL:
 * - Right Stick Y: Fine adjustment of servo position (up/down)
 * - Right Stick X: Coarse adjustment of servo position (left/right)
 * 
 * PRESET POSITIONS:
 * - A Button: Set to Low Angle (close targets)
 * - B Button: Set to Medium Angle (medium distance)
 * - X Button: Set to High Angle (far targets)
 * - Y Button: Set to Maximum Angle (longest range)
 * 
 * ADJUSTMENT MODES:
 * - D-Pad Up: Increase fine adjustment sensitivity
 * - D-Pad Down: Decrease fine adjustment sensitivity
 * - D-Pad Left: Decrease coarse adjustment sensitivity
 * - D-Pad Right: Increase coarse adjustment sensitivity
 * 
 * UTILITY:
 * - Left Bumper: Reset servo to center position
 * - Right Bumper: Toggle between manual and preset mode
 * - Left Trigger: Hold to enable continuous adjustment mode
 * - Right Trigger: Hold to enable micro-adjustment mode (very fine control)
 * 
 * ===== FEATURES =====
 * - Smooth servo positioning with configurable sensitivity
 * - Multiple preset positions for different shooting scenarios
 * - Fine and coarse adjustment modes
 * - Visual feedback showing current position and target
 * - Safety limits to prevent servo damage
 * - Telemetry showing angle calculations and servo status
 * 
 * Hardware Requirements:
 * - Servo named "angleServo" in robot configuration
 * 
 * Setup Notes:
 * - Adjust the SERVO_MIN and SERVO_MAX values based on your mechanical setup
 * - Modify preset positions based on your robot's shooting capabilities
 * - The servo positions are in the range 0.0 to 1.0 (servo standard)
 */
@TeleOp(name="🎯 Shooting Angle Control", group = "TeleOp")
@Disabled
public class ShootingAngleControlOpMode extends LinearOpMode {
    
    // === SERVO CONFIGURATION ===
    private Servo angleServo = null;
    
    // Servo position limits (adjust these based on your mechanical setup)
    private static final double SERVO_MIN = 0.0;        // Minimum safe position
    private static final double SERVO_MAX = 1.0;        // Maximum safe position
    private static final double SERVO_CENTER = 0.5;     // Center/neutral position
    
    // === PRESET POSITIONS ===
    // These positions correspond to different shooting angles
    // Adjust these values based on your robot's mechanical setup and testing
    private static final double PRESET_LOW_ANGLE = 0.2;      // Close targets
    private static final double PRESET_MEDIUM_ANGLE = 0.5;   // Medium distance
    private static final double PRESET_HIGH_ANGLE = 0.7;     // Far targets
    private static final double PRESET_MAX_ANGLE = 0.9;      // Longest range
    
    // === CONTROL VARIABLES ===
    private double currentPosition = SERVO_CENTER;
    private double targetPosition = SERVO_CENTER;
    
    // Sensitivity settings
    private double fineSensitivity = 0.01;      // Fine adjustment sensitivity
    private double coarseSensitivity = 0.05;    // Coarse adjustment sensitivity
    private double microSensitivity = 0.002;    // Micro adjustment sensitivity
    
    // Control modes
    private boolean presetMode = false;
    private boolean continuousMode = false;
    private boolean microMode = false;
    
    // Previous button states for edge detection
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevLeftBumper = false;
    private boolean prevRightBumper = false;
    
    // Position tracking for smooth movement
    private double lastStickY = 0.0;
    private double lastStickX = 0.0;
    
    @Override
    public void runOpMode() {
        // Initialize hardware
        initializeHardware();
        
        // Display startup information
        displayStartupInfo();
        
        // Wait for driver to press START
        waitForStart();
        
        telemetry.addData("Status", "Running Shooting Angle Control!");
        telemetry.update();
        
        // Main control loop
        while (opModeIsActive()) {
            // Handle all controls
            handleControls();
            
            // Update servo position
            updateServoPosition();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay for system stability
        }
        
        // Cleanup when opmode ends
        cleanup();
    }
    
    /**
     * Initialize servo hardware
     */
    private void initializeHardware() {
        try {
            angleServo = hardwareMap.get(Servo.class, "angleServo");
            angleServo.setPosition(SERVO_CENTER);
            currentPosition = SERVO_CENTER;
            targetPosition = SERVO_CENTER;
            
            telemetry.addData("✓ Angle Servo", "Initialized");
            telemetry.addData("Initial Position", "%.3f", SERVO_CENTER);
            telemetry.update();
        } catch (Exception e) {
            telemetry.addData("✗ Angle Servo", "ERROR: " + e.getMessage());
            telemetry.addData("⚠️ Warning", "Make sure 'angleServo' is configured in Robot Controller");
            telemetry.update();
            sleep(2000);
        }
        
        sleep(500); // Give hardware time to initialize
    }
    
    /**
     * Handle all gamepad controls
     */
    private void handleControls() {
        // Get current button states
        boolean currentA = gamepad1.a;
        boolean currentB = gamepad1.b;
        boolean currentX = gamepad1.x;
        boolean currentY = gamepad1.y;
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentDpadRight = gamepad1.dpad_right;
        boolean currentLeftBumper = gamepad1.left_bumper;
        boolean currentRightBumper = gamepad1.right_bumper;
        
        // === PRESET POSITION CONTROLS ===
        
        // A Button: Low Angle (close targets)
        if (currentA && !prevA) {
            setPresetPosition(PRESET_LOW_ANGLE, "Low Angle");
        }
        
        // B Button: Medium Angle (medium distance)
        if (currentB && !prevB) {
            setPresetPosition(PRESET_MEDIUM_ANGLE, "Medium Angle");
        }
        
        // X Button: High Angle (far targets)
        if (currentX && !prevX) {
            setPresetPosition(PRESET_HIGH_ANGLE, "High Angle");
        }
        
        // Y Button: Maximum Angle (longest range)
        if (currentY && !prevY) {
            setPresetPosition(PRESET_MAX_ANGLE, "Maximum Angle");
        }
        
        // === SENSITIVITY ADJUSTMENTS ===
        
        // D-Pad Up: Increase fine sensitivity
        if (currentDpadUp && !prevDpadUp) {
            fineSensitivity = Math.min(0.05, fineSensitivity + 0.005);
            gamepad1.rumble(50);
        }
        
        // D-Pad Down: Decrease fine sensitivity
        if (currentDpadDown && !prevDpadDown) {
            fineSensitivity = Math.max(0.001, fineSensitivity - 0.005);
            gamepad1.rumble(50);
        }
        
        // D-Pad Left: Decrease coarse sensitivity
        if (currentDpadLeft && !prevDpadLeft) {
            coarseSensitivity = Math.max(0.01, coarseSensitivity - 0.01);
            gamepad1.rumble(50);
        }
        
        // D-Pad Right: Increase coarse sensitivity
        if (currentDpadRight && !prevDpadRight) {
            coarseSensitivity = Math.min(0.1, coarseSensitivity + 0.01);
            gamepad1.rumble(50);
        }
        
        // === UTILITY CONTROLS ===
        
        // Left Bumper: Reset to center
        if (currentLeftBumper && !prevLeftBumper) {
            setPresetPosition(SERVO_CENTER, "Center Position");
        }
        
        // Right Bumper: Toggle preset mode
        if (currentRightBumper && !prevRightBumper) {
            presetMode = !presetMode;
            gamepad1.rumble(100);
        }
        
        // === MANUAL POSITIONING ===
        
        // Determine current sensitivity based on triggers
        double currentSensitivity = fineSensitivity;
        microMode = gamepad1.right_trigger > 0.3;
        continuousMode = gamepad1.left_trigger > 0.3;
        
        if (microMode) {
            currentSensitivity = microSensitivity;
        } else if (continuousMode) {
            currentSensitivity = coarseSensitivity;
        }
        
        // Right stick controls (only if not in preset mode or continuous mode is active)
        if (!presetMode || continuousMode) {
            double stickY = -gamepad1.right_stick_y; // Invert so up is positive
            double stickX = gamepad1.right_stick_x;
            
            // Apply deadzone
            if (Math.abs(stickY) < 0.1) stickY = 0.0;
            if (Math.abs(stickX) < 0.1) stickX = 0.0;
            
            // Calculate position changes
            double positionChangeY = stickY * currentSensitivity;
            double positionChangeX = stickX * currentSensitivity * 2.0; // X-axis is more sensitive
            
            // Apply position changes
            targetPosition += positionChangeY + positionChangeX;
            
            // Clamp to safe limits
            targetPosition = Range.clip(targetPosition, SERVO_MIN, SERVO_MAX);
            
            // Store for next iteration
            lastStickY = stickY;
            lastStickX = stickX;
        }
        
        // Update previous button states
        prevA = currentA;
        prevB = currentB;
        prevX = currentX;
        prevY = currentY;
        prevDpadUp = currentDpadUp;
        prevDpadDown = currentDpadDown;
        prevDpadLeft = currentDpadLeft;
        prevDpadRight = currentDpadRight;
        prevLeftBumper = currentLeftBumper;
        prevRightBumper = currentRightBumper;
    }
    
    /**
     * Set servo to a preset position
     */
    private void setPresetPosition(double position, String description) {
        targetPosition = Range.clip(position, SERVO_MIN, SERVO_MAX);
        presetMode = true;
        gamepad1.rumble(100);
        
        telemetry.addData("🎯 Preset Set", description);
        telemetry.addData("Position", "%.3f", targetPosition);
        telemetry.update();
    }
    
    /**
     * Update servo position smoothly
     */
    private void updateServoPosition() {
        if (angleServo != null) {
            // Smooth movement towards target
            double positionDifference = targetPosition - currentPosition;
            double moveSpeed = 0.05; // How fast to move towards target
            
            if (Math.abs(positionDifference) > 0.001) {
                currentPosition += positionDifference * moveSpeed;
                angleServo.setPosition(currentPosition);
            } else {
                currentPosition = targetPosition;
                angleServo.setPosition(currentPosition);
            }
        }
    }
    
    /**
     * Calculate approximate angle in degrees (for display purposes)
     */
    private double calculateAngleDegrees(double servoPosition) {
        // This is a rough calculation - adjust based on your mechanical setup
        // Assuming servo position 0.0 = -45 degrees, 1.0 = +45 degrees
        return (servoPosition - SERVO_CENTER) * 90.0;
    }
    
    /**
     * Update telemetry with comprehensive status information
     */
    private void updateTelemetry() {
        telemetry.addData("═══ SHOOTING ANGLE CONTROL ═══", "");
        
        // Servo status
        telemetry.addData("🎯 Servo Position", "%.3f", currentPosition);
        telemetry.addData("📐 Approximate Angle", "%.1f°", calculateAngleDegrees(currentPosition));
        telemetry.addData("🎯 Target Position", "%.3f", targetPosition);
        
        telemetry.addLine();
        
        // Control mode status
        telemetry.addData("Mode", presetMode ? "PRESET" : "MANUAL");
        telemetry.addData("Continuous Mode", continuousMode ? "ON" : "OFF");
        telemetry.addData("Micro Mode", microMode ? "ON" : "OFF");
        
        telemetry.addLine();
        
        // Sensitivity settings
        telemetry.addData("Fine Sensitivity", "%.3f", fineSensitivity);
        telemetry.addData("Coarse Sensitivity", "%.3f", coarseSensitivity);
        telemetry.addData("Micro Sensitivity", "%.3f", microSensitivity);
        
        telemetry.addLine();
        
        // Control instructions
        telemetry.addData("═══ CONTROLS ═══", "");
        telemetry.addData("Sticks", "R-Y: Fine Up/Down | R-X: Fine Left/Right");
        telemetry.addData("Presets", "A: Low | B: Med | X: High | Y: Max");
        telemetry.addData("Adjust", "DPad: Sensitivity | LB: Center | RB: Toggle Mode");
        telemetry.addData("Modes", "LT: Continuous | RT: Micro");
        
        telemetry.addLine();
        
        // Position indicators
        telemetry.addData("Position Range", "%.3f - %.3f", SERVO_MIN, SERVO_MAX);
        telemetry.addData("Center", "%.3f", SERVO_CENTER);
        
        // Visual position indicator
        int barLength = 20;
        int currentBarPos = (int) ((currentPosition - SERVO_MIN) / (SERVO_MAX - SERVO_MIN) * barLength);
        StringBuilder positionBar = new StringBuilder();
        for (int i = 0; i < barLength; i++) {
            if (i == currentBarPos) {
                positionBar.append("█");
            } else if (i == barLength / 2) {
                positionBar.append("|"); // Center marker
            } else {
                positionBar.append("─");
            }
        }
        telemetry.addData("Position Bar", positionBar.toString());
        
        telemetry.update();
    }
    
    /**
     * Display startup information
     */
    private void displayStartupInfo() {
        telemetry.clear();
        telemetry.addData("🎯", "Shooting Angle Control");
        telemetry.addData("Status", "Ready to Start!");
        telemetry.addLine();
        
        if (angleServo != null) {
            telemetry.addData("✓ Servo", "Connected and Ready");
            telemetry.addData("Initial Position", "%.3f (%.1f°)", SERVO_CENTER, calculateAngleDegrees(SERVO_CENTER));
        } else {
            telemetry.addData("✗ Servo", "Not Connected!");
            telemetry.addData("⚠️ Warning", "Check hardware configuration");
        }
        
        telemetry.addLine();
        telemetry.addData("Quick Start", "Use A/B/X/Y for presets");
        telemetry.addData("Manual Control", "Right stick for fine adjustment");
        telemetry.addData("Center Reset", "Left bumper to center");
        telemetry.update();
    }
    
    /**
     * Cleanup when opmode ends
     */
    private void cleanup() {
        // Return servo to center position
        if (angleServo != null) {
            angleServo.setPosition(SERVO_CENTER);
        }
        
        telemetry.addData("Status", "Shooting angle control stopped");
        telemetry.addData("Final Position", "%.3f (%.1f°)", SERVO_CENTER, calculateAngleDegrees(SERVO_CENTER));
        telemetry.update();
    }
}
