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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

/**
 * This OpMode demonstrates a ball intake system with adjustable speed control.
 * 
 * Control Scheme:
 * - Right Trigger: Increase intake speed
 * - Left Trigger: Decrease intake speed
 * - A Button: Toggle intake on/off
 * - B Button: Reverse intake direction (for clearing jams)
 * 
 * Features:
 * - Motor runs continuously at all times when enabled
 * - Smooth speed adjustment using triggers
 * - Emergency reverse function for clearing jams
 * - Visual feedback through telemetry
 * 
 * Hardware Requirements:
 * - One DcMotor named "intakeMotor" in robot configuration
 */
@TeleOp(name="Ball Intake", group = "TeleOp")
@Disabled
public class BallIntakeOpMode extends LinearOpMode {
    
    // Motor declaration
    private DcMotor intakeMotor = null;
    
    // Control variables
    private double intakePower = 0.0;  // Default intake speed (0% power)
    private final double powerIncrement = 0.05;  // How much to increase/decrease power per trigger press
    private final double minPower = 0.0;  // Minimum intake speed (0% power)
    private final double maxPower = 1.0;  // Maximum intake speed (100% power)
    
    // State variables
    private boolean intakeEnabled = true;  // Whether intake is currently running
    private boolean reverseMode = false;   // Whether intake is in reverse mode
    private boolean intakeDirection = true; // true = forward, false = reverse
    
    // Previous button states for edge detection
    private boolean prevBButton = false;
    
    @Override
    public void runOpMode() {
        // Initialize the hardware variables
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        
        // Set motor direction (adjust as needed for your robot)
        intakeMotor.setDirection(DcMotor.Direction.FORWARD);
        
        // Set motor to run without encoders
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        // Wait for the driver to press START
        telemetry.addData("Ball Intake", "Ready to Intake!");
        telemetry.addData("Intake Status", intakeEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Current Power", "%.2f", intakePower);
        telemetry.addData("Direction", reverseMode ? "REVERSE" : "FORWARD");
        telemetry.addData("Controls", "RT: Increase Speed | LT: Decrease Speed");
        telemetry.addData("Toggle", "B: Reverse Direction");
        telemetry.update();
        
        waitForStart();
        
        // Main loop
        while (opModeIsActive()) {
            // Handle button controls
            handleButtonControls();
            
            // Handle speed control
            handleSpeedControl();
            
            // Apply motor power
            applyMotorPower();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay to prevent overwhelming the system
        }
        
        // Stop motor when opmode ends
        stopIntake();
    }
    
    /**
     * Handle button controls for toggling intake and reverse mode
     */
    private void handleButtonControls() {
        boolean currentBButton = gamepad1.b;
        
        // Toggle reverse mode with B button
        if (currentBButton && !prevBButton) {
            reverseMode = !reverseMode;
        }
        
        // Update previous states
        prevBButton = currentBButton;
    }
    
    /**
     * Handle speed control based on trigger inputs
     */
    private void handleSpeedControl() {
        // Get trigger values (0.0 to 1.0)
        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        
        // Calculate power change based on triggers
        double powerChange = (rightTrigger - leftTrigger) * powerIncrement;
        
        // Apply power change
        intakePower += powerChange;
        
        // Clamp power values between min and max
        intakePower = Range.clip(intakePower, minPower, maxPower);
    }
    
    /**
     * Apply the calculated motor power to the hardware
     */
    private void applyMotorPower() {
        if (intakeEnabled) {
            // Calculate final power based on direction
            double finalPower = reverseMode ? -intakePower : intakePower;
            intakeMotor.setPower(finalPower);
        } else {
            // Stop motor if intake is disabled
            intakeMotor.setPower(0.0);
        }
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        telemetry.addData("Intake Status", intakeEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Current Power", "%.2f", intakePower);
        telemetry.addData("Direction", reverseMode ? "REVERSE" : "FORWARD");
        telemetry.addData("Actual Motor Power", "%.2f", intakeMotor.getPower());
        telemetry.addData("Right Trigger", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", "%.2f", gamepad1.left_trigger);
        telemetry.addData("B Button (Reverse)", gamepad1.b ? "PRESSED" : "RELEASED");
        
        telemetry.update();
    }
    
    /**
     * Stop the intake motor
     */
    private void stopIntake() {
        intakeMotor.setPower(0.0);
        intakeEnabled = false;
    }
}
