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

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystem.drivetrain.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.subsystem.vision.AprilTagVisionManager;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

/**
 * Autonomous OpMode demonstrating various autonomous capabilities including:
 * - RoadRunner trajectory following
 * - AprilTag detection and positioning
 * - Basic movement patterns
 * - Comprehensive telemetry
 * 
 * This OpMode serves as a template for creating more complex autonomous routines.
 * 
 * @author FIRST Robotics Team
 * @version 1.0
 */
@Autonomous(name="DecodeAuto", group="Concept")
@Disabled
public class DecodeAuto extends LinearOpMode {
    
    // Core components
    private MecanumDrive drive;
    private MecanumDrivetrain drivetrain;
    private AprilTagVisionManager visionManager;
    
    // Autonomous state
    private boolean targetFound = false;
    private AprilTagDetection desiredTag = null;
    private int autonomousStep = 0;
    
    // Configuration constants
    private static final double MOVE_SPEED = 0.5;
    private static final double TURN_SPEED = 0.3;
    private static final int DESIRED_TAG_ID = 1; // Change this to your desired AprilTag ID
    
    @Override
    public void runOpMode() {
        // Initialize components
        initializeRobot();
        
        // Display startup information
        displayStartupInfo();
        
        // Wait for driver to press start
        waitForStart();
        
        // Run autonomous sequence
        runAutonomousSequence();
        
        // Clean up resources
        cleanup();
    }
    
    /**
     * Initialize all robot components including drivetrain, RoadRunner, and vision system.
     */
    private void initializeRobot() {
        // Initialize RoadRunner drive
        Pose2d startPose = new Pose2d(0, 0, 0);
        drive = new MecanumDrive(hardwareMap, startPose);
        
        // Initialize basic drivetrain for simple movements
        drivetrain = new MecanumDrivetrain(hardwareMap);
        
        // Initialize vision system
        visionManager = new AprilTagVisionManager(hardwareMap, telemetry);
    }
    
    /**
     * Display startup information and configuration details.
     */
    private void displayStartupInfo() {
        telemetry.addData("Status", "Initialized");
        telemetry.addData("Drive System", "RoadRunner + Mecanum");
        telemetry.addData("Vision System", "AprilTag Detection Enabled");
        telemetry.addData("Target Tag ID", DESIRED_TAG_ID);
        telemetry.addData(">", "Touch START to begin autonomous");
        telemetry.update();
    }
    
    /**
     * Main autonomous sequence with multiple phases.
     */
    private void runAutonomousSequence() {
        telemetry.addData("Phase", "Starting Autonomous Sequence");
        telemetry.update();
        
        // Phase 1: Basic movement test
//        runBasicMovementTest();
        
        // Phase 2: RoadRunner trajectory
        runRoadRunnerTrajectory();
        
        // Phase 3: AprilTag detection and positioning
//        runAprilTagPositioning();
        
        // Phase 4: Final positioning
//        runFinalPositioning();
        
        telemetry.addData("Status", "Autonomous Complete");
        telemetry.update();
    }
    
    /**
     * Phase 1: Basic movement test using simple drivetrain commands.
     */
    private void runBasicMovementTest() {
        telemetry.addData("Phase", "1 - Basic Movement Test");
        telemetry.update();
        
        // Move forward
        drivetrain.moveRobot(MOVE_SPEED, 0, 0);
        sleep(1000);
        
        // Stop
        drivetrain.moveRobot(0, 0, 0);
        sleep(500);
        
        // Strafe right
        drivetrain.moveRobot(0, MOVE_SPEED, 0);
        sleep(1000);
        
        // Stop
        drivetrain.moveRobot(0, 0, 0);
        sleep(500);
        
        // Turn left
        drivetrain.moveRobot(0, 0, TURN_SPEED);
        sleep(1000);
        
        // Stop
        drivetrain.moveRobot(0, 0, 0);
        sleep(500);
        
        telemetry.addData("Phase 1", "Complete");
        telemetry.update();
    }
    
    /**
     * Phase 2: RoadRunner trajectory following.
     */
    private void runRoadRunnerTrajectory() {
        telemetry.addData("Phase", "2 - RoadRunner Trajectory");
        telemetry.update();
        
        try {
            // Create a simple square trajectory
            Actions.runBlocking(
                drive.actionBuilder(new Pose2d(0, 0, 0))
                    .strafeTo(new Vector2d(24, 0))  // Move forward 24 inches
                    .strafeTo(new Vector2d(24, 24)) // Strafe right 24 inches
                    .strafeTo(new Vector2d(0, 24))  // Move back 24 inches
                    .strafeTo(new Vector2d(0, 0))   // Strafe left back to start
                    .build()
            );
        } catch (Exception e) {
            telemetry.addData("Error", "RoadRunner trajectory failed: " + e.getMessage());
            telemetry.update();
        }
        
        telemetry.addData("Phase 2", "Complete");
        telemetry.update();
    }
    
    /**
     * Phase 3: AprilTag detection and positioning.
     */
    private void runAprilTagPositioning() {
        telemetry.addData("Phase", "3 - AprilTag Detection");
        telemetry.update();
        
        // Look for AprilTags for 3 seconds
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && (System.currentTimeMillis() - startTime) < 3000) {
            updateTargetDetection();
            
            if (targetFound) {
                telemetry.addData("Target Found", "ID: %d", desiredTag.id);
                telemetry.addData("Range", "%.1f inches", desiredTag.ftcPose.range);
                telemetry.addData("Bearing", "%.1f degrees", desiredTag.ftcPose.bearing);
                
                // Simple approach to the tag
                approachTarget();
                break;
            } else {
                telemetry.addData("Searching", "Looking for AprilTag ID %d", DESIRED_TAG_ID);
            }
            
            telemetry.update();
            sleep(50);
        }
        
        if (!targetFound) {
            telemetry.addData("Phase 3", "No target found, continuing...");
        } else {
            telemetry.addData("Phase 3", "Target approach complete");
        }
        telemetry.update();
    }
    
    /**
     * Phase 4: Final positioning and cleanup.
     */
    private void runFinalPositioning() {
        telemetry.addData("Phase", "4 - Final Positioning");
        telemetry.update();
        
        // Move to a final position
        try {
            Actions.runBlocking(
                drive.actionBuilder(drive.localizer.getPose())
                    .strafeTo(new Vector2d(12, 12))  // Move to final position
                    .turnTo(0)  // Face forward
                    .build()
            );
        } catch (Exception e) {
            telemetry.addData("Error", "Final positioning failed: " + e.getMessage());
            telemetry.update();
        }
        
        // Stop all movement
        drivetrain.moveRobot(0, 0, 0);
        
        telemetry.addData("Phase 4", "Complete");
        telemetry.update();
    }
    
    /**
     * Update target detection and find the desired AprilTag.
     */
    private void updateTargetDetection() {
        targetFound = false;
        desiredTag = null;
        
        // Find the desired tag using the vision manager
        desiredTag = visionManager.findDesiredTag();
        targetFound = (desiredTag != null);
    }
    
    /**
     * Simple approach to the detected AprilTag.
     */
    private void approachTarget() {
        if (!targetFound || desiredTag == null) return;
        
        telemetry.addData("Approaching", "Target ID %d", desiredTag.id);
        telemetry.update();
        
        // Simple approach: move forward until within 36 inches
        double targetDistance = 36.0;
        double currentDistance = desiredTag.ftcPose.range;
        
        if (currentDistance > targetDistance) {
            // Move forward slowly
            drivetrain.moveRobot(0.3, 0, 0);
            sleep(500);
            drivetrain.moveRobot(0, 0, 0);
        }
        
        telemetry.addData("Approach", "Complete - Distance: %.1f inches", currentDistance);
        telemetry.update();
    }
    
    /**
     * Clean up resources and stop all systems.
     */
    private void cleanup() {
        // Stop all movement
        drivetrain.moveRobot(0, 0, 0);
        
        // Close vision system
        if (visionManager != null) {
            visionManager.close();
        }
        
        telemetry.addData("Cleanup", "Complete");
        telemetry.update();
    }
}
