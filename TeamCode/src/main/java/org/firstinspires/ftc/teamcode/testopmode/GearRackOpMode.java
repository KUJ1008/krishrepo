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

package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * This OpMode controls a single gear rack driven by a standard servo motor.
 * 
 * Control Scheme:
 * - Right Stick Y-Axis: Control position directly
 *   - Push up: Move rack to extended position (1.0)
 *   - Push down: Move rack to retracted position (0.0)
 *   - Proportional control - stick position = servo position
 * - Right Trigger: Increment position (slow precise movement forward)
 * - Left Trigger: Decrement position (slow precise movement backward)
 * - A Button: Move to fully retracted position (0.0)
 * - B Button: Move to fully extended position (1.0)
 * - X Button: Move to center position (0.5)
 * - Y Button: Toggle between stick control and incremental control
 * - D-Pad Up: Fine increment forward
 * - D-Pad Down: Fine decrement backward
 * 
 * Features:
 * - Direct position control with joystick
 * - Fine incremental adjustment with triggers and D-pad
 * - Preset positions for quick access
 * - Two control modes: stick control and incremental control
 * - Visual feedback through telemetry
 * - Dead zone handling to prevent drift
 * 
 * Hardware Requirements:
 * - One standard Servo named "gearRackServo" in robot configuration
 * 
 * Notes:
 * - For standard servos: 0.0 = one extreme (retracted), 1.0 = other extreme (extended)
 * - Position range is typically 0-180 degrees depending on servo model
 * - If your gear rack extends in the opposite direction, invert the controls or use servo.setDirection()
 */
@TeleOp(name="Gear Rack Control", group = "TeleOp")
@Disabled
public class GearRackOpMode extends LinearOpMode {
    
    // Hardware declaration
    private Servo gearRackServo = null;
    
    // Servo control constants
    private static final double DEAD_ZONE = 0.05;  // Joystick dead zone threshold
    private static final double INCREMENT_AMOUNT = 0.01;  // Amount to change position per frame with triggers
    private static final double FINE_INCREMENT = 0.005;  // Smaller increment for D-pad fine control
    
    // Position settings
    private double targetPosition = 0.5;  // Current target position (0.0 to 1.0)
    private static final double MIN_POSITION = 0.0;
    private static final double MAX_POSITION = 1.0;
    
    // Control mode
    private boolean useStickControl = true;  // true = stick control, false = incremental only
    
    // Previous button states for edge detection
    private boolean prevAButton = false;
    private boolean prevBButton = false;
    private boolean prevXButton = false;
    private boolean prevYButton = false;
    
    @Override
    public void runOpMode() {
        // Initialize the servo hardware
        gearRackServo = hardwareMap.get(Servo.class, "gearRackServo");
        
        // Set servo direction (adjust if needed for your robot)
        gearRackServo.setDirection(Servo.Direction.FORWARD);
        
        // Set initial position to center
        gearRackServo.setPosition(targetPosition);
        
        // Display initialization info
        telemetry.addData("Gear Rack", "Ready to Run!");
        telemetry.addData("Initial Position", "%.3f (Center)", targetPosition);
        telemetry.addData("Control Mode", useStickControl ? "Stick Control" : "Incremental Only");
        telemetry.addLine();
        telemetry.addData("Controls", "Right Stick Y: Direct Position");
        telemetry.addData("", "RT/LT: Increment/Decrement");
        telemetry.addData("", "A: Retract | B: Extend | X: Center");
        telemetry.addData("", "Y: Toggle Control Mode");
        telemetry.addData("", "D-Pad Up/Down: Fine Control");
        telemetry.update();
        
        waitForStart();
        
        // Main control loop
        while (opModeIsActive()) {
            // Handle button controls
            handleButtonControls();
            
            // Handle position control
            handlePositionControl();
            
            // Apply servo position
            applyServoPosition();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay to prevent overwhelming the system
        }
        
        // Keep servo at last position when opmode ends
        // (Servos naturally hold position, no need to do anything special)
    }
    
    /**
     * Handle button controls for preset positions and mode toggle
     */
    private void handleButtonControls() {
        boolean currentAButton = gamepad1.a;
        boolean currentBButton = gamepad1.b;
        boolean currentXButton = gamepad1.x;
        boolean currentYButton = gamepad1.y;
        
        // A button: Move to fully retracted position (0.0)
        if (currentAButton && !prevAButton) {
            targetPosition = MIN_POSITION;
            gamepad1.rumble(100);
        }
        
        // B button: Move to fully extended position (1.0)
        if (currentBButton && !prevBButton) {
            targetPosition = MAX_POSITION;
            gamepad1.rumble(100);
        }
        
        // X button: Move to center position (0.5)
        if (currentXButton && !prevXButton) {
            targetPosition = 0.5;
            gamepad1.rumble(100);
        }
        
        // Y button: Toggle control mode
        if (currentYButton && !prevYButton) {
            useStickControl = !useStickControl;
            gamepad1.rumble(200);
        }
        
        // Update previous button states
        prevAButton = currentAButton;
        prevBButton = currentBButton;
        prevXButton = currentXButton;
        prevYButton = currentYButton;
    }
    
    /**
     * Handle position control using joystick, triggers, and D-pad
     */
    private void handlePositionControl() {
        // Stick control (if enabled)
        if (useStickControl) {
            double stickInput = -gamepad1.right_stick_y;  // Negative because stick Y is inverted
            
            // Apply dead zone
            if (Math.abs(stickInput) > DEAD_ZONE) {
                // Convert stick input (-1.0 to 1.0) to position (0.0 to 1.0)
                // Stick down (positive in raw) = 0.0 position
                // Stick up (negative in raw) = 1.0 position
                targetPosition = (stickInput + 1.0) / 2.0;
            }
        }
        
        // Trigger control (incremental adjustment)
        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        
        if (rightTrigger > 0.1) {
            targetPosition += INCREMENT_AMOUNT * rightTrigger;
        }
        if (leftTrigger > 0.1) {
            targetPosition -= INCREMENT_AMOUNT * leftTrigger;
        }
        
        // D-pad fine control
        if (gamepad1.dpad_up) {
            targetPosition += FINE_INCREMENT;
        }
        if (gamepad1.dpad_down) {
            targetPosition -= FINE_INCREMENT;
        }
        
        // Clamp position to valid range
        targetPosition = Range.clip(targetPosition, MIN_POSITION, MAX_POSITION);
    }
    
    /**
     * Apply the target position to the servo
     */
    private void applyServoPosition() {
        gearRackServo.setPosition(targetPosition);
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        // Calculate percentage for easier reading
        double positionPercent = targetPosition * 100;
        
        telemetry.addData("Control Mode", useStickControl ? "Stick Control" : "Incremental Only");
        telemetry.addData("Target Position", "%.3f (%.1f%%)", targetPosition, positionPercent);
        telemetry.addData("Actual Position", "%.3f", gearRackServo.getPosition());
        telemetry.addLine();
        
        // Show position status
        String positionStatus;
        if (targetPosition < 0.1) {
            positionStatus = "RETRACTED";
        } else if (targetPosition > 0.9) {
            positionStatus = "EXTENDED";
        } else if (Math.abs(targetPosition - 0.5) < 0.1) {
            positionStatus = "CENTER";
        } else if (targetPosition < 0.5) {
            positionStatus = "RETRACTING";
        } else {
            positionStatus = "EXTENDING";
        }
        telemetry.addData("Status", positionStatus);
        telemetry.addLine();
        
        // Control inputs
        telemetry.addData("Right Stick Y", "%.2f", -gamepad1.right_stick_y);
        telemetry.addData("Right Trigger", "%.2f (Increment)", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", "%.2f (Decrement)", gamepad1.left_trigger);
        telemetry.addLine();
        
        // Button states
        telemetry.addData("D-Pad Up", gamepad1.dpad_up ? "PRESSED (Fine +)" : "");
        telemetry.addData("D-Pad Down", gamepad1.dpad_down ? "PRESSED (Fine -)" : "");
        telemetry.addData("A Button", gamepad1.a ? "PRESSED (Retract)" : "");
        telemetry.addData("B Button", gamepad1.b ? "PRESSED (Extend)" : "");
        telemetry.addData("X Button", gamepad1.x ? "PRESSED (Center)" : "");
        telemetry.addData("Y Button", gamepad1.y ? "PRESSED (Toggle Mode)" : "");
        
        telemetry.update();
    }
}
