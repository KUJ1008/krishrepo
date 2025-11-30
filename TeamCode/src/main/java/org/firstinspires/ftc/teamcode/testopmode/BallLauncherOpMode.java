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
 * This OpMode demonstrates a ball launcher with three different control modes.
 * 
 * Control Scheme:
 * - Right Trigger: Increase motor power
 * - Left Trigger: Decrease motor power
 * - D-Pad Up: Switch to Both Motors mode
 * - D-Pad Right: Switch to Right Motor Only mode  
 * - D-Pad Left: Switch to Left Motor Only mode
 * 
 * Modes:
 * 1. Both Motors: Controls both launcher motors simultaneously
 * 2. Right Motor Only: Controls only the right launcher motor
 * 3. Left Motor Only: Controls only the left launcher motor
 * 
 * Hardware Requirements:
 * - Two DcMotors named "leftLauncher" and "rightLauncher" in robot configuration
 */
@TeleOp(name="Ball Launcher", group = "TeleOp")
@Disabled
public class BallLauncherOpMode extends LinearOpMode {
    
    // Motor declarations
    private DcMotor leftLauncherMotor = null;
    private DcMotor rightLauncherMotor = null;
    
    // Control variables
    private double leftMotorPower = 0.0;
    private double rightMotorPower = 0.0;
    private double powerIncrement = 0.05;  // How much to increase/decrease power per trigger press
    
    // Mode enumeration
    private enum LauncherMode {
        BOTH_MOTORS,
        RIGHT_MOTOR_ONLY,
        LEFT_MOTOR_ONLY
    }
    
    private LauncherMode currentMode = LauncherMode.BOTH_MOTORS;
    
    // Previous button states for edge detection
    private boolean prevDpadUp = false;
    private boolean prevDpadRight = false;
    private boolean prevDpadLeft = false;
    
    @Override
    public void runOpMode() {
        // Initialize the hardware variables
        leftLauncherMotor = hardwareMap.get(DcMotor.class, "leftLauncher");
        rightLauncherMotor = hardwareMap.get(DcMotor.class, "rightLauncher");
        
        // Set motor directions (adjust as needed for your robot)
        leftLauncherMotor.setDirection(DcMotor.Direction.FORWARD);
        rightLauncherMotor.setDirection(DcMotor.Direction.FORWARD);
        
        // Set motors to run without encoders
        leftLauncherMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightLauncherMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        // Wait for the driver to press START
        telemetry.addData("Ball Launcher", "Ready to Launch!");
        telemetry.addData("Mode", currentMode.toString());
        telemetry.addData("Left Motor Power", "%.2f", leftMotorPower);
        telemetry.addData("Right Motor Power", "%.2f", rightMotorPower);
        telemetry.addData("Controls", "RT: Increase | LT: Decrease");
        telemetry.addData("Mode Switch", "DPad Up: Both | DPad Right: Right Only | DPad Left: Left Only");
        telemetry.update();
        
        waitForStart();
        
        // Main loop
        while (opModeIsActive()) {
            // Handle mode switching
            handleModeSwitching();
            
            // Handle power control
            handlePowerControl();
            
            // Apply motor powers
            applyMotorPowers();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay to prevent overwhelming the system
        }
        
        // Stop all motors when opmode ends
        stopAllMotors();
    }
    
    /**
     * Handle mode switching based on D-Pad inputs
     */
    private void handleModeSwitching() {
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadRight = gamepad1.dpad_right;
        boolean currentDpadLeft = gamepad1.dpad_left;
        
        // Check for edge detection (button press, not hold)
        if (currentDpadUp && !prevDpadUp) {
            currentMode = LauncherMode.BOTH_MOTORS;
        } else if (currentDpadRight && !prevDpadRight) {
            currentMode = LauncherMode.RIGHT_MOTOR_ONLY;
        } else if (currentDpadLeft && !prevDpadLeft) {
            currentMode = LauncherMode.LEFT_MOTOR_ONLY;
        }
        
        // Update previous states
        prevDpadUp = currentDpadUp;
        prevDpadRight = currentDpadRight;
        prevDpadLeft = currentDpadLeft;
    }
    
    /**
     * Handle power control based on trigger inputs
     */
    private void handlePowerControl() {
        // Get trigger values (0.0 to 1.0)
        double rightTrigger = gamepad1.right_trigger;
        double leftTrigger = gamepad1.left_trigger;
        
        // Calculate power changes
        double powerChange = (rightTrigger - leftTrigger) * powerIncrement;
        
        // Apply power changes based on current mode
        switch (currentMode) {
            case BOTH_MOTORS:
                leftMotorPower += powerChange;
                rightMotorPower += powerChange;
                break;
                
            case RIGHT_MOTOR_ONLY:
                rightMotorPower += powerChange;
                break;
                
            case LEFT_MOTOR_ONLY:
                leftMotorPower += powerChange;
                break;
        }
        
        // Clamp power values between 0.0 and 1.0
        leftMotorPower = Range.clip(leftMotorPower, 0.0, 1.0);
        rightMotorPower = Range.clip(rightMotorPower, 0.0, 1.0);
    }
    
    /**
     * Apply the calculated motor powers to the hardware
     */
    private void applyMotorPowers() {
        leftLauncherMotor.setPower(leftMotorPower);
        rightLauncherMotor.setPower(rightMotorPower);
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        telemetry.addData("Mode", currentMode.toString());
        telemetry.addData("Left Motor Power", "%.2f", leftMotorPower);
        telemetry.addData("Right Motor Power", "%.2f", rightMotorPower);
        telemetry.addData("Right Trigger", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Left Trigger", "%.2f", gamepad1.left_trigger);
        
        telemetry.update();
    }
    
    /**
     * Stop all motors
     */
    private void stopAllMotors() {
        leftLauncherMotor.setPower(0.0);
        rightLauncherMotor.setPower(0.0);
        leftMotorPower = 0.0;
        rightMotorPower = 0.0;
    }
}
