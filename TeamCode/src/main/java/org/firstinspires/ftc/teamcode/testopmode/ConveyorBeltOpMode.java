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
 * This OpMode controls a conveyor belt motor that pushes balls up a ramp to the outtake.
 * 
 * Control Scheme:
 * - Right Trigger: Increase conveyor speed
 * - Left Trigger: Decrease conveyor speed
 * - B Button: Toggle direction (forward/reverse)
 * - Y Button: Quick stop (emergency stop)
 * - A Button: Resume operation after emergency stop
 * 
 * Features:
 * - Conveyor runs continuously at all times (unless emergency stopped)
 * - Smooth speed adjustment using triggers
 * - Reversible direction for clearing jams or retrieving balls
 * - Emergency stop capability
 * - Visual feedback through telemetry
 * 
 * Hardware Requirements:
 * - One DcMotor named "conveyorMotor" in robot configuration
 */
@TeleOp(name="Conveyor Belt Control", group = "TeleOp")
@Disabled
public class ConveyorBeltOpMode extends LinearOpMode {
    
    // Motor declaration
    private DcMotor conveyorMotor = null;
    
    // Control variables
    private double conveyorSpeed = 0.0;  // Default speed (50% power)
    private final double speedIncrement = 0.1;  // How much to increase/decrease speed per frame
    private final double minSpeed = 0.0;  // Minimum speed (0% power)
    private final double maxSpeed = 1.0;  // Maximum speed (100% power)
    
    // State variables
    private boolean isRunning = true;  // Whether conveyor is currently running
    private boolean isReversed = false;  // Direction: false = forward (up ramp), true = reverse (down ramp)
    
    // Previous button states for edge detection
    private boolean prevBButton = false;
    private boolean prevYButton = false;
    private boolean prevAButton = false;
    
    @Override
    public void runOpMode() {
        // Initialize the hardware variables
        conveyorMotor = hardwareMap.get(DcMotor.class, "conveyorMotor");
        
        // Set motor direction (adjust as needed for your robot)
        conveyorMotor.setDirection(DcMotor.Direction.FORWARD);
        
        // Set motor to run without encoders for continuous operation
        conveyorMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        // Set zero power behavior to brake for safety
        conveyorMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        
        // Wait for the driver to press START
        telemetry.addData("Conveyor Belt", "Ready to Run!");
        telemetry.addData("Status", isRunning ? "RUNNING" : "STOPPED");
        telemetry.addData("Current Speed", "%.1f%%", conveyorSpeed * 100);
        telemetry.addData("Direction", isReversed ? "REVERSE (Down)" : "FORWARD (Up)");
        telemetry.addLine();
        telemetry.addData("Controls", "RT: Speed Up | LT: Slow Down");
        telemetry.addData("", "B: Toggle Direction | Y: Emergency Stop | A: Resume");
        telemetry.update();
        
        waitForStart();
        
        // Main loop - conveyor runs continuously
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
        stopConveyor();
    }
    
    /**
     * Handle button controls for direction toggle, stop, and resume
     */
    private void handleButtonControls() {
        boolean currentBButton = gamepad1.b;
        boolean currentYButton = gamepad1.y;
        boolean currentAButton = gamepad1.a;
        
        // Toggle direction with B button (only if running)
        if (currentBButton && !prevBButton && isRunning) {
            isReversed = !isReversed;
            // Play a brief haptic feedback if available
            gamepad1.rumble(100);
        }
        
        // Emergency stop with Y button
        if (currentYButton && !prevYButton) {
            isRunning = false;
            gamepad1.rumble(200);
        }
        
        // Resume operation with A button
        if (currentAButton && !prevAButton) {
            isRunning = true;
            gamepad1.rumble(100);
        }
        
        // Update previous states
        prevBButton = currentBButton;
        prevYButton = currentYButton;
        prevAButton = currentAButton;
    }
    
    /**
     * Handle speed control based on trigger inputs
     */
    private void handleSpeedControl() {
        // Get trigger values (0.0 to 1.0)
        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        
        // Calculate speed change based on triggers
        double speedChange = (rightTrigger - leftTrigger) * speedIncrement;
        
        // Apply speed change
        conveyorSpeed += speedChange;
        
        // Clamp speed values between min and max
        conveyorSpeed = Range.clip(conveyorSpeed, minSpeed, maxSpeed);
    }
    
    /**
     * Apply the calculated motor power to the hardware
     */
    private void applyMotorPower() {
        if (isRunning) {
            // Calculate final power based on direction
            // Positive = forward (up ramp), Negative = reverse (down ramp)
            double finalPower = isReversed ? -conveyorSpeed : conveyorSpeed;
            conveyorMotor.setPower(finalPower);
        } else {
            // Stop motor if emergency stopped
            conveyorMotor.setPower(0.0);
        }
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        telemetry.addData("Status", isRunning ? "RUNNING" : "STOPPED");
        telemetry.addData("Current Speed", "%.1f%%", conveyorSpeed * 100);
        telemetry.addData("Direction", isReversed ? "REVERSE (Down)" : "FORWARD (Up)");
        telemetry.addData("Actual Motor Power", "%.3f", conveyorMotor.getPower());
        telemetry.addLine();
        telemetry.addData("Right Trigger", "%.2f (Speed Up)", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", "%.2f (Slow Down)", gamepad1.left_trigger);
        telemetry.addLine();
        telemetry.addData("B Button", gamepad1.b ? "PRESSED (Toggle Dir)" : "");
        telemetry.addData("Y Button", gamepad1.y ? "PRESSED (Stop)" : "");
        telemetry.addData("A Button", gamepad1.a ? "PRESSED (Resume)" : "");
        
        telemetry.update();
    }
    
    /**
     * Stop the conveyor motor
     */
    private void stopConveyor() {
        conveyorMotor.setPower(0.0);
        isRunning = false;
    }
}

