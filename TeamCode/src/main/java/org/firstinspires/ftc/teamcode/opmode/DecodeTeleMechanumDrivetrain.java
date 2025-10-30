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
 import com.qualcomm.robotcore.util.Range;

 import org.firstinspires.ftc.teamcode.config.AprilTagConfig;
 import org.firstinspires.ftc.teamcode.subsystem.drivetrain.MecanumDrivetrain;
 import org.firstinspires.ftc.teamcode.subsystem.vision.AprilTagCameraProcessor;
 import org.firstinspires.ftc.teamcode.subsystem.vision.AprilTagVisionManager;
 import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

 /**
  * Refactored OpMode for autonomous driving to AprilTags using a Holonomic (Mecanum) drivetrain.
  *
  * This OpMode demonstrates:
  * - Modular architecture with separate classes for different responsibilities
  * - Enhanced camera visualization with FTC Dashboard integration
  * - Clean separation of concerns between vision, driving, and control logic
  * - Configurable parameters through AprilTagConfig class
  *
  * For an introduction to AprilTags, see:
  * https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_intro/apriltag-intro.html
  *
  * When an AprilTag is detected, the SDK provides location and orientation relative to the camera.
  * This information is used to automatically drive the robot to the desired position.
  *
  * Controls:
  * - Left stick: Manual forward/back and strafe control
  * - Right stick: Manual rotation control
  * - Left Bumper: Hold to enable automatic "Drive to target" mode
  *
  * Under "Drive To Target" mode, the robot:
  * 1) Rotates to keep the Tag centered on the camera frame
  * 2) Strafes to approach directly in front of the tag
  * 3) Drives towards the Tag to achieve the desired distance
  *
  * All configuration parameters can be adjusted in the AprilTagConfig class.
  *
  * @author FIRST Robotics Team
  * @version 2.0 (Refactored)
  */

 @TeleOp(name="DecodeTele Mechanum Drivetrain", group = "Concept")
 @Disabled
 public class DecodeTeleMechanumDrivetrain extends LinearOpMode {
    
     // Core components
     private MecanumDrivetrain drivetrain;
     private AprilTagVisionManager visionManager;
    
     // Control variables
     private boolean targetFound = false;
     private AprilTagDetection desiredTag = null;
     private double drive = 0;
     private double strafe = 0;
     private double turn = 0;

     @Override
     public void runOpMode() {
         // Initialize components
         initializeRobot();
        
         // Display startup information
         displayStartupInfo();
        
         // Wait for driver to press start
         waitForStart();
        
         // Main control loop
         while (opModeIsActive()) {
             updateTargetDetection();
             updateControlMode();
             updateTelemetry();
             drivetrain.moveRobot(drive, strafe, turn);
             sleep(10);
         }
        
         // Clean up resources
         if (visionManager != null) {
             visionManager.close();
         }
     }
    
     /**
      * Initialize all robot components including drivetrain and vision system.
      */
     private void initializeRobot() {
         // Initialize drivetrain
         drivetrain = new MecanumDrivetrain(hardwareMap);
        
         // Initialize vision system
         visionManager = new AprilTagVisionManager(hardwareMap, telemetry);
     }
    
     /**
      * Display startup information and configuration details.
      */
     private void displayStartupInfo() {
         telemetry.addData("Camera preview on/off", "3 dots, Camera Stream");
         telemetry.addData("FTC Dashboard", "Vision feed available at " + AprilTagConfig.DASHBOARD_URL);
         telemetry.addData("Configuration", "Desired Tag ID: %d, Distance: %.1f inches",
                          AprilTagConfig.DESIRED_TAG_ID, AprilTagConfig.DESIRED_DISTANCE_INCHES);
         telemetry.addData(">", "Touch START to start OpMode");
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
        
         // Log any tags we're skipping
         if (!targetFound) {
             logSkippedTags();
         }
     }
    
     /**
      * Log information about tags that are detected but not being tracked.
      */
     private void logSkippedTags() {
         java.util.List<AprilTagDetection> detections = visionManager.getDetections();
         if (detections != null) {
             for (AprilTagDetection detection : detections) {
                 if (detection.metadata != null) {
                     if (AprilTagConfig.DESIRED_TAG_ID >= 0 && detection.id != AprilTagConfig.DESIRED_TAG_ID) {
                         telemetry.addData("Skipping", "Tag ID %d is not desired", detection.id);
                     }
                 } else {
                     telemetry.addData("Unknown", "Tag ID %d is not in TagLibrary", detection.id);
                 }
             }
         }
     }
    
     /**
      * Update control mode based on gamepad input and target detection.
      */
     private void updateControlMode() {
         if (gamepad1.left_bumper && targetFound) {
             // Automatic drive-to-target mode
             calculateAutoDriveCommands();
         } else {
             // Manual control mode
             calculateManualDriveCommands();
         }
     }
    
     /**
      * Calculate drive commands for automatic target following.
      */
     private void calculateAutoDriveCommands() {
         // Calculate errors for PID control
         double rangeError = desiredTag.ftcPose.range - AprilTagConfig.DESIRED_DISTANCE_INCHES;
         double headingError = desiredTag.ftcPose.bearing;
         double yawError = desiredTag.ftcPose.yaw;
        
         // Apply gains and limits
         drive = Range.clip(rangeError * AprilTagConfig.SPEED_GAIN,
                           -AprilTagConfig.MAX_AUTO_SPEED, AprilTagConfig.MAX_AUTO_SPEED);
         turn = Range.clip(headingError * AprilTagConfig.TURN_GAIN,
                          -AprilTagConfig.MAX_AUTO_TURN, AprilTagConfig.MAX_AUTO_TURN);
         strafe = Range.clip(-yawError * AprilTagConfig.STRAFE_GAIN,
                            -AprilTagConfig.MAX_AUTO_STRAFE, AprilTagConfig.MAX_AUTO_STRAFE);
     }
    
     /**
      * Calculate drive commands for manual control.
      */
     private void calculateManualDriveCommands() {
         // Apply manual control with speed reduction for better control
         drive = -gamepad1.left_stick_y / AprilTagConfig.MANUAL_DRIVE_REDUCTION;
         strafe = -gamepad1.left_stick_x / AprilTagConfig.MANUAL_STRAFE_REDUCTION;
         turn = -gamepad1.right_stick_x / AprilTagConfig.MANUAL_TURN_REDUCTION;
     }
    
     /**
      * Update telemetry display with current status information.
      */
     private void updateTelemetry() {
         if (targetFound) {
             displayTargetFoundInfo();
         } else {
             telemetry.addData("\n>", "Drive using joysticks to find valid target\n");
         }
        
         displayControlModeInfo();
         displayVisionStatus();
        
         telemetry.update();
     }
    
     /**
      * Display information when a target is found.
      */
     private void displayTargetFoundInfo() {
         telemetry.addData("\n>", "HOLD Left-Bumper to Drive to Target\n");
         telemetry.addData("Found", "ID %d (%s)", desiredTag.id, desiredTag.metadata.name);
         telemetry.addData("Range", "%5.1f inches", desiredTag.ftcPose.range);
         telemetry.addData("Bearing", "%3.0f degrees", desiredTag.ftcPose.bearing);
         telemetry.addData("Yaw", "%3.0f degrees", desiredTag.ftcPose.yaw);
     }
    
     /**
      * Display current control mode information.
      */
     private void displayControlModeInfo() {
         if (gamepad1.left_bumper && targetFound) {
             telemetry.addData("Mode", "AUTO - Drive %5.2f, Strafe %5.2f, Turn %5.2f", drive, strafe, turn);
         } else {
             telemetry.addData("Mode", "MANUAL - Drive %5.2f, Strafe %5.2f, Turn %5.2f", drive, strafe, turn);
         }
     }
    
     /**
      * Display vision system status information.
      */
     private void displayVisionStatus() {
         if (visionManager != null && visionManager.getCameraProcessor() != null) {
             AprilTagCameraProcessor processor = visionManager.getCameraProcessor();
             telemetry.addData("Vision Stream", "Active - %d detections, %d draws",
                              processor.getDetectionCount(), processor.getDrawCount());
             telemetry.addData("Camera Feed", "Available at FTC Dashboard");
         }
     }

 }
