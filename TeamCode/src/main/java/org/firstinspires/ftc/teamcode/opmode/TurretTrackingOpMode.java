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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystem.drivetrain.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.subsystem.vision.AprilTagVisionManager;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

/**
 * TeleOp OpMode that demonstrates turret tracking of AprilTags while the robot moves.
 * 
 * Features:
 * - Continuous AprilTag detection and tracking
 * - PID-controlled turret motor for smooth tracking
 * - Manual robot movement while maintaining turret lock
 * - Real-time telemetry and status updates
 * - Configurable tracking parameters
 * 
 * Controls:
 * - Left stick: Robot movement (forward/back, strafe)
 * - Right stick: Robot rotation
 * - A button: Toggle turret tracking on/off
 * - B button: Reset turret to center position
 * - X button: Cycle through available AprilTags
 * - Y button: Lock onto specific AprilTag
 * 
 * @author FIRST Robotics Team
 * @version 1.0
 */
@TeleOp(name="Turret Tracking", group="TeleOp")
@Disabled
public class TurretTrackingOpMode extends LinearOpMode {
    
    // Core components
    private MecanumDrivetrain drivetrain;
    private AprilTagVisionManager visionManager;
    private DcMotorEx turretMotor;
    
    // Turret control variables
    private boolean turretTrackingEnabled = true;
    private boolean turretLocked = false;
    private int targetTagId = -1; // -1 for any tag
    private double turretTargetAngle = 0.0;
    private double turretCurrentAngle = 0.0;
    private double turretPower = 0.0;
    
    // PID control variables for turret
    private double lastError = 0.0;
    private double integral = 0.0;
    private double derivative = 0.0;
    private ElapsedTime pidTimer = new ElapsedTime();
    
    // Movement control
    private static final double DRIVE_SPEED = TurretConfig.MAX_DRIVE_SPEED;
    private static final double STRAFE_SPEED = TurretConfig.MAX_STRAFE_SPEED;
    private static final double TURN_SPEED = TurretConfig.MAX_TURN_SPEED;
    
    // AprilTag tracking
    private AprilTagDetection currentTarget = null;
    private boolean targetFound = false;
    private double lastTargetBearing = 0.0;
    private ElapsedTime lastTargetTime = new ElapsedTime();
    
    @Override
    public void runOpMode() {
        // Initialize robot components
        initializeRobot();
        
        // Display startup information
        displayStartupInfo();
        
        // Wait for driver to press start
        waitForStart();
        
        // Reset timers
        pidTimer.reset();
        lastTargetTime.reset();
        
        // Main control loop
        while (opModeIsActive()) {
            // Update turret tracking
            updateTurretTracking();
            
            // Handle robot movement
            handleRobotMovement();
            
            // Handle button controls
            handleButtonControls();
            
            // Update telemetry
            updateTelemetry();
            
            // Small delay to prevent excessive CPU usage
            sleep(20);
        }
        
        // Clean up resources
        cleanup();
    }
    
    /**
     * Initialize all robot components including drivetrain, turret motor, and vision system.
     */
    private void initializeRobot() {
        // Initialize drivetrain
        drivetrain = new MecanumDrivetrain(hardwareMap);
        
        // Initialize turret motor
        turretMotor = hardwareMap.get(DcMotorEx.class, TurretConfig.TURRET_MOTOR_NAME);
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        // Initialize vision system
        visionManager = new AprilTagVisionManager(hardwareMap, telemetry);
        
        telemetry.addData("Status", "Robot Initialized");
        telemetry.update();
    }
    
    /**
     * Display startup information and configuration details.
     */
    private void displayStartupInfo() {
        telemetry.addData("Status", "Ready to Start");
        telemetry.addData("Turret Motor", TurretConfig.TURRET_MOTOR_NAME);
        telemetry.addData("Tracking", turretTrackingEnabled ? "Enabled" : "Disabled");
        telemetry.addData("Target Tag", targetTagId == -1 ? "Any" : String.valueOf(targetTagId));
        telemetry.addData("Controls", "A: Toggle Tracking, B: Reset Turret, X: Cycle Tags, Y: Lock Tag");
        telemetry.addData(">", "Touch START to begin");
        telemetry.update();
    }
    
    /**
     * Update turret tracking based on AprilTag detection.
     */
    private void updateTurretTracking() {
        if (!turretTrackingEnabled) {
            turretPower = 0.0;
            return;
        }
        
        // Get current turret angle from encoder
        turretCurrentAngle = getTurretAngle();
        
        // Look for AprilTags
        updateTargetDetection();
        
        if (targetFound && currentTarget != null) {
            // Calculate target angle based on AprilTag bearing
            double targetBearing = currentTarget.ftcPose.bearing;
            turretTargetAngle = turretCurrentAngle + targetBearing;
            
            // Clamp target angle to valid range
            turretTargetAngle = TurretConfig.clampAngle(turretTargetAngle);
            
            // Update last target time
            lastTargetTime.reset();
            lastTargetBearing = targetBearing;
        } else {
            // No target found, maintain last position or slowly return to center
            if (lastTargetTime.seconds() > TurretConfig.TARGET_TIMEOUT) {
                turretTargetAngle = 0.0; // Return to center
            }
        }
        
        // Calculate PID output for turret
        turretPower = calculateTurretPID();
        
        // Apply power to turret motor
        turretMotor.setPower(turretPower);
    }
    
    /**
     * Update target detection and find the desired AprilTag.
     */
    private void updateTargetDetection() {
        targetFound = false;
        currentTarget = null;
        
        if (turretLocked && targetTagId != -1) {
            // Look for specific locked tag
            currentTarget = visionManager.findDesiredTag();
            if (currentTarget != null && currentTarget.id == targetTagId) {
                targetFound = true;
            }
        } else {
            // Look for any tag or specific target
            currentTarget = visionManager.findDesiredTag();
            targetFound = (currentTarget != null);
        }
    }
    
    /**
     * Calculate PID output for turret control.
     */
    private double calculateTurretPID() {
        double error = turretTargetAngle - turretCurrentAngle;
        
        // Normalize error to [-180, 180]
        while (error > 180) error -= 360;
        while (error < -180) error += 360;
        
        // Calculate integral term
        double deltaTime = pidTimer.seconds();
        integral += error * deltaTime;
        
        // Calculate derivative term
        derivative = (error - lastError) / deltaTime;
        
        // Calculate PID output
        double output = TurretConfig.TURRET_KP * error + TurretConfig.TURRET_KI * integral + TurretConfig.TURRET_KD * derivative;
        
        // Apply power limits
        output = Math.max(-TurretConfig.TURRET_MAX_POWER, Math.min(TurretConfig.TURRET_MAX_POWER, output));
        
        // Apply minimum power threshold
        if (Math.abs(output) < TurretConfig.TURRET_MIN_POWER && Math.abs(error) > TurretConfig.TURRET_TOLERANCE) {
            output = Math.signum(output) * TurretConfig.TURRET_MIN_POWER;
        } else if (Math.abs(error) <= TurretConfig.TURRET_TOLERANCE) {
            output = 0.0;
        }
        
        // Update for next iteration
        lastError = error;
        pidTimer.reset();
        
        return output;
    }
    
    /**
     * Handle robot movement based on gamepad input.
     */
    private void handleRobotMovement() {
        // Get gamepad input
        double drive = -gamepad1.left_stick_y * DRIVE_SPEED;
        double strafe = gamepad1.left_stick_x * STRAFE_SPEED;
        double turn = gamepad1.right_stick_x * TURN_SPEED;
        
        // Apply movement
        drivetrain.moveRobot(drive, strafe, turn);
    }
    
    /**
     * Handle button controls for turret and tracking.
     */
    private void handleButtonControls() {
        // Toggle turret tracking (A button)
        if (gamepad1.a) {
            if (!gamepad1.a) { // Button released
                turretTrackingEnabled = !turretTrackingEnabled;
                if (!turretTrackingEnabled) {
                    turretPower = 0.0;
                    turretMotor.setPower(0.0);
                }
            }
        }
        
        // Reset turret to center (B button)
        if (gamepad1.b) {
            if (!gamepad1.b) { // Button released
                turretTargetAngle = 0.0;
                turretLocked = false;
                targetTagId = -1;
            }
        }
        
        // Cycle through available AprilTags (X button)
        if (gamepad1.x) {
            if (!gamepad1.x) { // Button released
                cycleThroughTags();
            }
        }
        
        // Lock onto current AprilTag (Y button)
        if (gamepad1.y) {
            if (!gamepad1.y) { // Button released
                if (targetFound && currentTarget != null) {
                    turretLocked = true;
                    targetTagId = currentTarget.id;
                }
            }
        }
    }
    
    /**
     * Cycle through available AprilTags for targeting.
     */
    private void cycleThroughTags() {
        // This is a simple implementation - you could make it more sophisticated
        if (targetFound && currentTarget != null) {
            targetTagId = currentTarget.id;
            turretLocked = true;
        } else {
            targetTagId = -1;
            turretLocked = false;
        }
    }
    
    /**
     * Get current turret angle from encoder.
     */
    private double getTurretAngle() {
        int encoderTicks = turretMotor.getCurrentPosition();
        return TurretConfig.encoderTicksToAngle(encoderTicks);
    }
    
    /**
     * Update telemetry with current status and debugging information.
     */
    private void updateTelemetry() {
        // Basic status
        telemetry.addData("Status", "Running");
        telemetry.addData("Turret Tracking", turretTrackingEnabled ? "ON" : "OFF");
        telemetry.addData("Turret Locked", turretLocked ? "YES" : "NO");
        telemetry.addData("Target Tag ID", targetTagId == -1 ? "Any" : String.valueOf(targetTagId));
        
        // Turret information
        telemetry.addData("Turret Angle", "%.1f°", turretCurrentAngle);
        telemetry.addData("Turret Target", "%.1f°", turretTargetAngle);
        telemetry.addData("Turret Power", "%.2f", turretPower);
        
        // AprilTag information
        if (targetFound && currentTarget != null) {
            telemetry.addData("AprilTag Found", "ID: %d", currentTarget.id);
            telemetry.addData("Range", "%.1f inches", currentTarget.ftcPose.range);
            telemetry.addData("Bearing", "%.1f degrees", currentTarget.ftcPose.bearing);
            telemetry.addData("Elevation", "%.1f degrees", currentTarget.ftcPose.elevation);
        } else {
            telemetry.addData("AprilTag Found", "None");
        }
        
        // PID debugging
        telemetry.addData("PID Error", "%.2f", lastError);
        telemetry.addData("PID Integral", "%.2f", integral);
        telemetry.addData("PID Derivative", "%.2f", derivative);
        
        // Controls reminder
        telemetry.addData("Controls", "A:Toggle B:Reset X:Cycle Y:Lock");
        
        telemetry.update();
    }
    
    /**
     * Clean up resources and stop all systems.
     */
    private void cleanup() {
        // Stop all movement
        drivetrain.moveRobot(0, 0, 0);
        turretMotor.setPower(0);
        
        // Close vision system
        if (visionManager != null) {
            visionManager.close();
        }
        
        telemetry.addData("Status", "Stopped");
        telemetry.update();
    }
}
