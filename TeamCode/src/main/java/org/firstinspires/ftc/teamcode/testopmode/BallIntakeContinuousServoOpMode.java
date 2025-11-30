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

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

/**
 * This OpMode demonstrates a ball intake system using a continuous servo motor with direct trigger control.
 * 
 * Control Scheme:
 * - Right Trigger: Control forward speed (proportional to trigger pressure)
 * - Left Trigger: Control reverse speed (proportional to trigger pressure)
 * - A Button: Toggle intake on/off
 * 
 * Features:
 * - Direct proportional control: servo speed matches trigger pressure
 * - Right trigger controls forward direction
 * - Left trigger controls reverse direction (for clearing jams)
 * - Servo stops when no trigger is pressed
 * - Visual feedback through telemetry
 * 
 * Hardware Requirements:
 * - One CRServo (continuous rotation servo) named "intakeServo" in robot configuration
 * 
 * Note: The servo power ranges from -1.0 (full reverse) to 1.0 (full forward), with 0.0 being stopped
 */
@TeleOp(name="Ball Intake Continuous Servo", group = "TeleOp")
//@Disabled
public class BallIntakeContinuousServoOpMode extends LinearOpMode {
    
    // Servo declaration
    private CRServo intakeServo = null;
    
    // Control variables
    private double intakeSpeed = 0.0;  // Current servo speed (0.0 = stop, negative = reverse, positive = forward)
    private final double stopPosition = 0.0;  // Servo position for stop
    
    // State variables
    private boolean intakeEnabled = true;  // Whether intake is currently running
    
    // Previous button states for edge detection
    private boolean prevAButton = false;
    
    @Override
    public void runOpMode() {
        // Initialize the hardware variables
        intakeServo = hardwareMap.get(CRServo.class, "intakeServo");
        
        // Set servo direction (adjust as needed for your robot)
        intakeServo.setDirection(CRServo.Direction.REVERSE);
        
        // Initialize servo to stop position
        intakeServo.setPower(stopPosition);
        
        // Wait for the driver to press START
        telemetry.addData("Ball Intake Continuous Servo", "Ready to Intake!");
        telemetry.addData("Intake Status", intakeEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Current Speed", "%.2f", intakeSpeed);
        telemetry.addData("Controls", "RT: Forward Speed | LT: Reverse Speed");
        telemetry.addData("Toggle", "A: Enable/Disable");
        telemetry.addData("Info", "Trigger controls servo speed directly");
        telemetry.update();
        
        waitForStart();
        
        // Main loop
        while (opModeIsActive()) {
            // Handle button controls
            handleButtonControls();
            
            // Handle speed control
            handleSpeedControl();
            
            // Apply servo power
            applyServoPower();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay to prevent overwhelming the system
        }
        
        // Stop servo when opmode ends
        stopIntake();
    }
    
    /**
     * Handle button controls for toggling intake
     */
    private void handleButtonControls() {
        boolean currentAButton = gamepad1.a;
        
        // Toggle intake enabled/disabled with A button
        if (currentAButton && !prevAButton) {
            intakeEnabled = !intakeEnabled;
        }
        
        // Update previous state
        prevAButton = currentAButton;
    }
    
    /**
     * Handle speed control based on trigger inputs - direct control
     */
    private void handleSpeedControl() {
        // Get trigger values (0.0 to 1.0)
        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        
        // Directly set speed based on trigger values
        // Right trigger = forward speed, Left trigger = reverse speed
        if (rightTrigger > 0.1) {
            intakeSpeed = rightTrigger;  // Forward speed (0.0 to 1.0)
        } else if (leftTrigger > 0.1) {
            intakeSpeed = -leftTrigger;  // Reverse speed (0.0 to -1.0)
        } else {
            intakeSpeed = 0.0;  // Stop when no trigger is pressed
        }
    }
    
    /**
     * Apply the calculated servo power to the hardware
     */
    private void applyServoPower() {
        if (intakeEnabled) {
            // Apply speed directly to servo
            // intakeSpeed ranges from -1.0 (full reverse) to 1.0 (full forward)
            intakeServo.setPower(intakeSpeed);
        } else {
            // Stop servo if intake is disabled
            intakeServo.setPower(stopPosition);
        }
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        String direction;
        if (intakeSpeed > 0) {
            direction = "FORWARD";
        } else if (intakeSpeed < 0) {
            direction = "REVERSE";
        } else {
            direction = "STOPPED";
        }
        
        telemetry.addData("Intake Status", intakeEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Current Speed", "%.2f", intakeSpeed);
        telemetry.addData("Direction", direction);
        telemetry.addData("Actual Servo Power", "%.2f", intakeServo.getPower());
        telemetry.addData("Right Trigger (Forward)", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Left Trigger (Reverse)", "%.2f", gamepad1.left_trigger);
        telemetry.addData("A Button (Enable/Disable)", gamepad1.a ? "PRESSED" : "RELEASED");
        telemetry.addData("Info", "Trigger controls speed directly");
        
        telemetry.update();
    }
    
    /**
     * Stop the intake servo
     */
    private void stopIntake() {
        intakeServo.setPower(stopPosition);
        intakeEnabled = false;
    }
}
