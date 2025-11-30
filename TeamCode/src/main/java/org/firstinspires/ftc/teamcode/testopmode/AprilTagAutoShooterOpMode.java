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

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * AprilTag Auto-Shooter OpMode
 * 
 * This OpMode uses AprilTag detection to automatically calculate and control:
 * - Launch motor speeds (two DC motors)
 * - Launch angle (servo motor)
 * - Shooting trajectory to hit the target at the AprilTag location
 * 
 * The system uses physics-based ballistics calculations to determine the optimal
 * launch parameters based on the AprilTag's 3D pose (position and orientation).
 * 
 * ===== CONTROLS =====
 * 
 * SHOOTING:
 * - Right Bumper: Activate launcher motors and shoot
 * - A Button: Toggle auto-aim mode (automatic calculations based on AprilTag)
 * - B Button: Manual fire at current settings
 * 
 * MANUAL ADJUSTMENTS:
 * - D-Pad Up: Increase launch angle
 * - D-Pad Down: Decrease launch angle
 * - D-Pad Right: Increase launcher power
 * - D-Pad Left: Decrease launcher power
 * 
 * TARGET SELECTION:
 * - X Button: Lock onto next detected AprilTag
 * - Y Button: Toggle between any AprilTag or specific target ID
 * 
 * ===== FEATURES =====
 * - Automatic ballistics calculations using projectile motion physics
 * - Real-time AprilTag 3D pose estimation
 * - Dynamic power and angle adjustment based on distance and elevation
 * - Compensation for target height differences
 * - Visual feedback with comprehensive telemetry
 * - Manual override capabilities
 * - Safety limits and error handling
 * 
 * Hardware Requirements:
 * - Two goBILDA 6000rpm DcMotors (5203 series) named "leftLauncher" and "rightLauncher"
 * - Servo named "angleServo" 
 * - Camera (Webcam or built-in phone camera) mounted at 40° angle on ramp
 * 
 * IMPORTANT SETUP NOTES:
 * - Camera is tilted 40° on ramp - only X coordinate is transformed for horizontal distance
 * - Camera Z is IGNORED - height comes from known physical measurements
 * - Ball launches off 40° ramp - servo adjusts angle RELATIVE to ramp
 * - Actual launch angle = Ramp base angle (40°) + Servo adjustment angle
 * 
 * HEIGHT SETUP (CRITICAL - MEASURE THESE!):
 * - AprilTag center: 32 inches above ground (measured)
 * - Target offset: +10 inches above AprilTag → 42 inches total target height
 * - Launcher height: 10 inches above ground (MEASURE your robot!)
 * - Target elevation: 42 - 10 = 32 inches ABOVE launcher (shooting UPWARD)
 * 
 * - All telemetry shows both absolute angles and ramp-relative angles
 * 
 * Physics Model:
 * - Uses standard projectile motion equations
 * - Accounts for gravity, initial velocity, and launch angle
 * - Compensates for elevation differences between launcher and target
 * - HIGH ARC trajectory: Uses steeper angles (+10° boost) for parabolic flight
 * - Adjust ARCH_BOOST_DEGREES constant to increase/decrease arc (0-20° range)
 * - Higher arc = better obstacle clearance, longer flight time
 * - Configured for 5-inch diameter game ball
 */
@TeleOp(name="🎯 AprilTag Auto-Shooter", group = "Advanced")
@Disabled
public class AprilTagAutoShooterOpMode extends LinearOpMode {
    
    // ==================== HARDWARE ====================
    private DcMotorEx leftLauncherMotor = null;
    private DcMotorEx rightLauncherMotor = null;
    private Servo angleServo = null;
    
    // ==================== VISION ====================
    private static final boolean USE_WEBCAM = true;
    private static final int DESIRED_TAG_ID = -1;  // -1 for any tag
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagDetection targetTag = null;
    
    // FTC Dashboard
    private FtcDashboard dashboard;
    
    // ==================== CONFIGURATION ====================
    
    // Servo Configuration
    private static final double SERVO_MIN_POSITION = 0.0;
    private static final double SERVO_MAX_POSITION = 1.0;
    private static final double SERVO_DEFAULT_POSITION = 0.0;
    
    // Servo angle mapping (adjust based on your mechanical setup)
    // These values map servo position (0.0-1.0) to actual launch angle in degrees
    private static final double MIN_LAUNCH_ANGLE_DEGREES = 40.0;  // Lowest angle (close targets)
    private static final double MAX_LAUNCH_ANGLE_DEGREES = 80.0;  // Highest angle (far targets)
    
    // Trajectory style configuration
    // ARCH_BOOST: Add extra degrees to launch angle for higher, more parabolic trajectory
    // 0 = standard ballistic curve, 5-10 = moderate arch, 15+ = high rainbow shot
    private static final double ARCH_BOOST_DEGREES = 15.0;  // Extra angle for more arch
    
    // goBILDA 6000rpm Motor Specifications (5203 series)
    private static final double MOTOR_TICKS_PER_REV = 28.0;        // Encoder counts per revolution at motor
    private static final double MOTOR_MAX_RPM = 6000.0;            // Maximum free speed
    
    // Motor Configuration
    private static final double MIN_LAUNCHER_POWER = 0.3;
    private static final double MAX_LAUNCHER_POWER = 1.0;
    private static final double DEFAULT_LAUNCHER_POWER = 0.7;
    private static final double POWER_INCREMENT = 0.05;
    
    
    // Physics Constants (adjust based on your ball and launcher characteristics)
    private static final double GRAVITY = 386.4;  // inches/s² (32.2 ft/s² * 12)
    private static final double BALL_DIAMETER = 5.0;  // inches (game ball diameter)
    
    // Launcher Characteristics (CALIBRATE THESE FOR YOUR ROBOT!)
    // These determine the relationship between motor RPM and ball exit velocity
    // For 6000rpm motors: At max RPM with typical launcher wheels, expect high exit velocity
    // Assuming 2-inch diameter launcher wheels: circumference = 2π inches
    // At 6000 RPM = 100 rev/sec → 100 * 2π ≈ 628 inches/sec theoretical (≈52 ft/s)
    // Real-world exit velocity is typically 70-90% of wheel surface speed due to compression/slip
    // With a 5-inch diameter ball, compression and contact patch affect energy transfer
    // INCREASED for longer range shots - adjust based on your actual performance
    private static final double MAX_BALL_VELOCITY = 565.0;  // inches/s at full power (~47 ft/s) - 90% efficiency
    private static final double MIN_BALL_VELOCITY = 150.0;  // inches/s at 30% power (~12.5 ft/s)
    
    // AprilTag physical location
    private static final double APRILTAG_HEIGHT_ABOVE_GROUND = 32.0;  // inches - actual measured height
    
    // Target offset (if AprilTag is not exactly at the goal center)
    private static final double TARGET_HEIGHT_OFFSET = 15.0;  // inches above/below AprilTag
    private static final double TARGET_HORIZONTAL_OFFSET = 0.0;  // inches left/right of AprilTag
    
    // Camera mounting angle (IMPORTANT!)
    private static final double CAMERA_TILT_ANGLE_DEGREES = 40.0;  // Camera mounted at 40° angle on ramp
    private static final double CAMERA_TILT_ANGLE_RADIANS = Math.toRadians(CAMERA_TILT_ANGLE_DEGREES);
    
    // Launcher mounting angle (CRITICAL FOR BALLISTICS!)
    private static final double LAUNCHER_RAMP_ANGLE_DEGREES = 40.0;  // Ball launches off 40° ramp
    // Servo adjusts angle RELATIVE to the ramp, so actual launch angle = RAMP + SERVO adjustment
    
    // Launcher physical position
    private static final double LAUNCHER_HEIGHT_ABOVE_GROUND = 10.0;  // inches - MEASURE and adjust this!
    
    // Launcher physical offset from camera (adjust for your robot)
    private static final double LAUNCHER_FORWARD_OFFSET = 0.0;  // inches forward from camera
    
    // ==================== STATE VARIABLES ====================
    private double currentLauncherPower = DEFAULT_LAUNCHER_POWER;
    private double currentServoPosition = SERVO_DEFAULT_POSITION;
    private double targetLaunchAngle = 45.0;  // degrees
    private boolean autoAimEnabled = false;
    private boolean targetLocked = false;
    private int currentTargetId = DESIRED_TAG_ID;
    
    // Calculated values
    private double calculatedPower = 0.0;
    private double calculatedAngle = 0.0;
    private double targetDistance = 0.0;
    private double targetElevation = 0.0;
    private double requiredVelocityRaw = 0.0;  // Before clamping
    private double requiredVelocityClamped = 0.0;  // After clamping
    private boolean velocityClamped = false;
    
    // Button states for edge detection
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevX = false;
    private boolean prevY = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    
    @Override
    public void runOpMode() {
        // Initialize FTC Dashboard
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        
        // Initialize hardware
        initializeHardware();
        
        // Initialize AprilTag detection
        initAprilTag();
        
        // Display startup info
        telemetry.addData("🎯", "AprilTag Auto-Shooter Ready!");
        telemetry.addData("Status", "Press START to begin");
        telemetry.addData("Camera", USE_WEBCAM ? "Webcam" : "Phone Camera");
        telemetry.addData("Target ID", currentTargetId == -1 ? "Any AprilTag" : "Tag #" + currentTargetId);
        telemetry.update();
        
        waitForStart();
        
        // Start camera stream to dashboard
        if (USE_WEBCAM) {
            setManualExposure(6, 250);  // Low exposure for better detection
        }
        dashboard.startCameraStream(visionPortal, 0);
        
        // Main loop
        while (opModeIsActive()) {
            // Detect AprilTags
            detectAprilTags();
            
            // Handle controls
            handleControls();
            
            // Calculate shooting parameters if auto-aim is enabled
            if (autoAimEnabled && targetTag != null) {
                calculateShootingParameters();
                applyCalculatedParameters();
            }
            
            // Update motor powers based on triggers
            updateLauncherMotors();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20);
        }
        
        // Cleanup
        stopLauncher();
        dashboard.stopCameraStream();
    }
    
    /**
     * Initialize all hardware components
     */
    private void initializeHardware() {
        try {
            // Initialize launcher motors (goBILDA 6000rpm motors)
            leftLauncherMotor = hardwareMap.get(DcMotorEx.class, "leftLauncher");
            rightLauncherMotor = hardwareMap.get(DcMotorEx.class, "rightLauncher");
            
            leftLauncherMotor.setDirection(DcMotor.Direction.FORWARD);
            rightLauncherMotor.setDirection(DcMotor.Direction.REVERSE);
            
            // Reset encoders and configure for velocity control
            leftLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            
            // Use RUN_USING_ENCODER for velocity-based control with 6000rpm motors
            leftLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            
            leftLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            
            telemetry.addData("✓ Launcher Motors", "goBILDA 6000rpm Initialized");
            
            // Initialize angle servo
            angleServo = hardwareMap.get(Servo.class, "angleServo");
            angleServo.setDirection(Servo.Direction.REVERSE);
            angleServo.setPosition(SERVO_DEFAULT_POSITION);
            currentServoPosition = SERVO_DEFAULT_POSITION;
            
            telemetry.addData("✓ Angle Servo", "Initialized");
            
        } catch (Exception e) {
            telemetry.addData("✗ Hardware Error", e.getMessage());
            telemetry.addData("⚠️", "Check robot configuration!");
        }
        
        telemetry.update();
        sleep(500);
    }
    
    /**
     * Initialize AprilTag processor and vision portal
     */
    private void initAprilTag() {
        // Create AprilTag processor
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setDrawTagOutline(true)
                .build();
        
        aprilTag.setDecimation(2);  // Balance between range and speed
        
        // Create vision portal
        if (USE_WEBCAM) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(640, 480))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .build();
        } else {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(BuiltinCameraDirection.BACK)
                    .addProcessor(aprilTag)
                    .build();
        }
    }
    
    /**
     * Set manual camera exposure for better AprilTag detection
     */
    private void setManualExposure(int exposureMS, int gain) {
        if (visionPortal == null) return;
        
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            while (!isStopRequested() && visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                sleep(20);
            }
        }
        
        if (!isStopRequested()) {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                sleep(50);
            }
            exposureControl.setExposure((long)exposureMS, TimeUnit.MILLISECONDS);
            sleep(20);
            
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(gain);
            sleep(20);
        }
    }
    
    /**
     * Detect AprilTags and select target
     */
    private void detectAprilTags() {
        targetTag = null;
        targetLocked = false;
        
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null && (currentTargetId < 0 || detection.id == currentTargetId)) {
                targetTag = detection;
                targetLocked = true;
                break;
            }
        }
    }
    
    /**
     * Handle gamepad controls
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
        
        // Toggle auto-aim mode
        if (currentA && !prevA) {
            autoAimEnabled = !autoAimEnabled;
            gamepad1.rumble(autoAimEnabled ? 200 : 100);
        }
        
        // Manual fire (not used with right bumper, but kept for compatibility)
        if (currentB && !prevB) {
            // Quick burst feedback
            gamepad1.rumble(100);
        }
        
        // Lock to next AprilTag
        if (currentX && !prevX) {
            // Cycle through detected tags
            gamepad1.rumble(50);
        }
        
        // Toggle target ID mode
        if (currentY && !prevY) {
            currentTargetId = (currentTargetId == -1) ? 1 : -1;
            gamepad1.rumble(100);
        }
        
        // Manual angle adjustments (only when auto-aim is disabled)
        if (!autoAimEnabled) {
            if (currentDpadUp && !prevDpadUp) {
                adjustAngle(5.0);  // Increase angle by 5 degrees
            }
            if (currentDpadDown && !prevDpadDown) {
                adjustAngle(-5.0);  // Decrease angle by 5 degrees
            }
            
            // Manual power adjustments
            if (currentDpadRight && !prevDpadRight) {
                adjustPower(POWER_INCREMENT);
            }
            if (currentDpadLeft && !prevDpadLeft) {
                adjustPower(-POWER_INCREMENT);
            }
        }
        
        // Update previous states
        prevA = currentA;
        prevB = currentB;
        prevX = currentX;
        prevY = currentY;
        prevDpadUp = currentDpadUp;
        prevDpadDown = currentDpadDown;
        prevDpadLeft = currentDpadLeft;
        prevDpadRight = currentDpadRight;
    }
    
    /**
     * Calculate optimal shooting parameters based on AprilTag detection
     * Uses projectile motion physics to determine launch angle and velocity
     * 
     * SIMPLIFIED APPROACH:
     * - Horizontal distance: Camera X × cos(40°) - simple projection to ground plane
     * - Vertical height: Uses KNOWN physical heights (ignores camera Z)
     * - More reliable and easier to calibrate than full 3D transformation
     */
    private void calculateShootingParameters() {
        if (targetTag == null) return;
        
        // Get AprilTag pose information in CAMERA frame (tilted 40°)
        // ftcPose provides: x (forward), y (strafe), z (up), range, bearing, yaw, pitch, roll
        double cameraX = targetTag.ftcPose.x;  // Forward in camera frame
        double cameraY = targetTag.ftcPose.y;  // Lateral in camera frame
        
        // SIMPLIFIED APPROACH: Ignore camera Z, use known physical heights instead
        // Camera is tilted 40°, so we only need to transform X for horizontal distance
        // Z (height) comes from known physical measurements
        double cosAngle = Math.cos(CAMERA_TILT_ANGLE_RADIANS);
        
        // Transform camera X to horizontal distance (project onto horizontal plane)
        // When camera is tilted up 40°, its "forward" axis has both horizontal and vertical components
        // Horizontal component = X_camera * cos(40°)
        double robotX = cameraX * cosAngle;  // Horizontal distance to target
        double robotY = cameraY;  // Lateral unchanged
        
        // Apply offsets in robot frame
        double targetX = robotX + LAUNCHER_FORWARD_OFFSET;
        double targetY = robotY + TARGET_HORIZONTAL_OFFSET;
        
        // Calculate target elevation using KNOWN absolute heights
        // This is more reliable than camera transformation alone
        double knownElevation = APRILTAG_HEIGHT_ABOVE_GROUND - LAUNCHER_HEIGHT_ABOVE_GROUND;
        double targetZ = knownElevation + TARGET_HEIGHT_OFFSET;
        
        // Calculate horizontal distance (ignoring lateral offset for now)
        targetDistance = Math.sqrt(targetX * targetX + targetY * targetY);
        targetElevation = targetZ;
        
        // Use ballistics equations to calculate optimal launch angle and velocity
        // For projectile motion: range = (v² * sin(2θ)) / g + vertical compensation
        
        // HIGH ARC TRAJECTORY - uses steeper angles for more parabolic flight
        // Higher angles = more arch, longer flight time, better for clearing obstacles
        // ARCH_BOOST adds extra degrees to create rainbow trajectory
        double angleRadians;
        double requiredVelocity;
        
        if (Math.abs(targetElevation) < 1.0) {
            // Near level shot - use high angle for arch
            angleRadians = Math.toRadians(40.0 + ARCH_BOOST_DEGREES);
        } else if (targetElevation > 0) {
            // Shooting upward - use steep angle for high arc
            // Base angle 38° + elevation-based adjustment + arch boost
            double elevationRatio = targetElevation / targetDistance;
            double baseAngle = 38.0 + elevationRatio * 15.0;
            angleRadians = Math.toRadians(baseAngle + ARCH_BOOST_DEGREES);
        } else {
            // Shooting downward - increase angle even more
            angleRadians = Math.toRadians(45.0 + ARCH_BOOST_DEGREES - (targetElevation / targetDistance) * 10.0);
        }
        
        // Calculate required velocity using range equation solved for v
        // range = (v² * sin(2θ)) / g, solving for v:
        // v = sqrt((range * g) / sin(2θ))
        // But we need to account for elevation change, so use the full trajectory equation:
        
        double cosTheta = Math.cos(angleRadians);
        
        // Solve quadratic equation for initial velocity
        // Using: h = x*tan(θ) - (g*x²)/(2*v²*cos²(θ))
        // Rearranged: v² = (g*x²)/(2*cos²(θ)*(x*tan(θ) - h))
        
        double numerator = GRAVITY * targetDistance * targetDistance;
        double denominator = 2.0 * cosTheta * cosTheta * (targetDistance * Math.tan(angleRadians) - targetElevation);
        
        if (denominator > 0) {
            requiredVelocity = Math.sqrt(numerator / denominator);
        } else {
            // Fallback: use empirical formula
            requiredVelocity = Math.sqrt(targetDistance * GRAVITY / Math.sin(2.0 * angleRadians));
        }
        
        // Track raw velocity before clamping
        requiredVelocityRaw = requiredVelocity;
        
        // Clamp velocity to achievable range
        requiredVelocity = Range.clip(requiredVelocity, MIN_BALL_VELOCITY, MAX_BALL_VELOCITY);
        requiredVelocityClamped = requiredVelocity;
        velocityClamped = (requiredVelocityRaw > MAX_BALL_VELOCITY || requiredVelocityRaw < MIN_BALL_VELOCITY);
        
        // Convert velocity to motor power (linear approximation)
        calculatedPower = (requiredVelocity - MIN_BALL_VELOCITY) / (MAX_BALL_VELOCITY - MIN_BALL_VELOCITY);
        calculatedPower = calculatedPower * (MAX_LAUNCHER_POWER - MIN_LAUNCHER_POWER) + MIN_LAUNCHER_POWER;
        calculatedPower = Range.clip(calculatedPower, MIN_LAUNCHER_POWER, MAX_LAUNCHER_POWER);
        
        // Convert angle to degrees
        calculatedAngle = Math.toDegrees(angleRadians);
        calculatedAngle = Range.clip(calculatedAngle, MIN_LAUNCH_ANGLE_DEGREES, MAX_LAUNCH_ANGLE_DEGREES);
        
        // Add safety margins and empirical adjustments for energy losses
        // Compensates for: friction, air resistance, ball deformation, motor inefficiencies
        // Higher arcs need MORE power since more velocity goes vertical vs horizontal
        double powerBoost = 1.35;  // Base 35% boost for energy losses
        
        // Additional boost for high arc trajectories - steeper angles need more power
        // For every degree of arch boost, add 1% more power
        if (ARCH_BOOST_DEGREES > 0) {
            powerBoost += (ARCH_BOOST_DEGREES * 0.01);  // +10% for 10° arch boost
        }
        
        calculatedPower *= powerBoost;
        calculatedPower = Range.clip(calculatedPower, MIN_LAUNCHER_POWER, MAX_LAUNCHER_POWER);
    }
    
    /**
     * Apply calculated parameters to motors and servo
     * IMPORTANT: Converts absolute launch angle to ramp-relative servo angle
     */
    private void applyCalculatedParameters() {
        currentLauncherPower = calculatedPower;
        targetLaunchAngle = calculatedAngle;  // This is absolute angle from horizontal
        
        // Convert absolute launch angle to ramp-relative angle for servo
        // Example: To launch at 45° absolute with 40° ramp → servo adjusts +5° from ramp
        double rampRelativeAngle = calculatedAngle - LAUNCHER_RAMP_ANGLE_DEGREES;
        
        // Map ramp-relative angle to servo position
        // MIN_LAUNCH_ANGLE_DEGREES = 20° absolute → -20° relative to 40° ramp
        // MAX_LAUNCH_ANGLE_DEGREES = 70° absolute → +30° relative to 40° ramp
        double minRelativeAngle = MIN_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;
        double maxRelativeAngle = MAX_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;
        
        double angleRatio = (rampRelativeAngle - minRelativeAngle) / (maxRelativeAngle - minRelativeAngle);
        currentServoPosition = SERVO_MIN_POSITION + angleRatio * (SERVO_MAX_POSITION - SERVO_MIN_POSITION);
        currentServoPosition = Range.clip(currentServoPosition, SERVO_MIN_POSITION, SERVO_MAX_POSITION);
        
        // Set servo position
        if (angleServo != null) {
            angleServo.setPosition(currentServoPosition);
        }
    }
    
    /**
     * Manually adjust launch angle (absolute angle from horizontal)
     * Automatically converts to ramp-relative servo position
     */
    private void adjustAngle(double deltaAngle) {
        targetLaunchAngle += deltaAngle;
        targetLaunchAngle = Range.clip(targetLaunchAngle, MIN_LAUNCH_ANGLE_DEGREES, MAX_LAUNCH_ANGLE_DEGREES);
        
        // Convert absolute angle to ramp-relative for servo
        double rampRelativeAngle = targetLaunchAngle - LAUNCHER_RAMP_ANGLE_DEGREES;
        double minRelativeAngle = MIN_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;
        double maxRelativeAngle = MAX_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;
        
        double angleRatio = (rampRelativeAngle - minRelativeAngle) / (maxRelativeAngle - minRelativeAngle);
        currentServoPosition = SERVO_MIN_POSITION + angleRatio * (SERVO_MAX_POSITION - SERVO_MIN_POSITION);
        currentServoPosition = Range.clip(currentServoPosition, SERVO_MIN_POSITION, SERVO_MAX_POSITION);
        
        if (angleServo != null) {
            angleServo.setPosition(currentServoPosition);
        }
        
        gamepad1.rumble(50);
    }
    
    /**
     * Manually adjust launcher power
     */
    private void adjustPower(double deltaPower) {
        currentLauncherPower += deltaPower;
        currentLauncherPower = Range.clip(currentLauncherPower, MIN_LAUNCHER_POWER, MAX_LAUNCHER_POWER);
        gamepad1.rumble(50);
    }
    
    /**
     * Update launcher motor powers based on right bumper input
     */
    private void updateLauncherMotors() {
        boolean rightBumper = gamepad1.right_bumper;
        
        double motorPower = 0.0;
        
        if (rightBumper) {
            // Launch mode - use calculated or manual power
            motorPower = currentLauncherPower;
        }
        
        // Apply power to motors
        if (leftLauncherMotor != null) {
            leftLauncherMotor.setPower(motorPower);
        }
        if (rightLauncherMotor != null) {
            rightLauncherMotor.setPower(motorPower);
        }
    }
    
    /**
     * Stop launcher motors
     */
    private void stopLauncher() {
        if (leftLauncherMotor != null) {
            leftLauncherMotor.setPower(0.0);
        }
        if (rightLauncherMotor != null) {
            rightLauncherMotor.setPower(0.0);
        }
    }
    
    /**
     * Update telemetry with comprehensive status information
     */
    private void updateTelemetry() {
        telemetry.addData("═══════════════════════════", "");
        telemetry.addData("🎯", "APRILTAG AUTO-SHOOTER");
        telemetry.addData("═══════════════════════════", "");
        
        // Auto-aim status
        telemetry.addLine();
        telemetry.addData("Auto-Aim", autoAimEnabled ? "✓ ENABLED" : "✗ Disabled");
        telemetry.addData("Target Lock", targetLocked ? "✓ LOCKED" : "✗ Searching...");
        telemetry.addData("Target ID", currentTargetId == -1 ? "Any Tag" : "Tag #" + currentTargetId);
        
        // AprilTag information
        if (targetTag != null) {
            telemetry.addLine();
            telemetry.addData("───── TARGET INFO ─────", "");
            telemetry.addData("Detected Tag", "ID %d (%s)", targetTag.id, 
                             targetTag.metadata != null ? targetTag.metadata.name : "Unknown");
            telemetry.addData("Range", "%.1f inches", targetTag.ftcPose.range);
            telemetry.addData("Bearing", "%.1f°", targetTag.ftcPose.bearing);
            telemetry.addData("Position", "X:%.1f Y:%.1f Z:%.1f", 
                             targetTag.ftcPose.x, targetTag.ftcPose.y, targetTag.ftcPose.z);
            
            // Camera frame coordinates (tilted 40°)
            telemetry.addLine();
            telemetry.addData("───── CAMERA DETECTION ─────", "");
            telemetry.addData("Camera X (forward)", "%.1f inches", targetTag.ftcPose.x);
            telemetry.addData("Camera Y (lateral)", "%.1f inches", targetTag.ftcPose.y);
            telemetry.addData("Camera Z (ignored)", "%.1f inches (not used)", targetTag.ftcPose.z);
            telemetry.addData("Range", "%.1f inches", targetTag.ftcPose.range);
            
            // Calculate horizontal distance (simple projection)
            double cosAngle = Math.cos(CAMERA_TILT_ANGLE_RADIANS);
            double horizontalDist = targetTag.ftcPose.x * cosAngle;
            
            telemetry.addLine();
            telemetry.addData("───── HORIZONTAL DISTANCE ─────", "");
            telemetry.addData("Camera tilt", "%.0f° upward", CAMERA_TILT_ANGLE_DEGREES);
            telemetry.addData("Calculation", "%.1f × cos(40°) = %.1f", 
                             targetTag.ftcPose.x, horizontalDist);
            telemetry.addData("Horizontal distance", "%.1f inches", horizontalDist);
            
            telemetry.addLine();
            telemetry.addData("───── HEIGHT CALCULATION ─────", "");
            telemetry.addData("AprilTag height", "%.1f inches (known)", APRILTAG_HEIGHT_ABOVE_GROUND);
            telemetry.addData("Target offset", "+%.1f inches above tag", TARGET_HEIGHT_OFFSET);
            telemetry.addData("Target total height", "%.1f inches", 
                             APRILTAG_HEIGHT_ABOVE_GROUND + TARGET_HEIGHT_OFFSET);
            
            telemetry.addLine();
            telemetry.addData("Launcher height", "%.1f inches", LAUNCHER_HEIGHT_ABOVE_GROUND);
            double targetElevationCalc = (APRILTAG_HEIGHT_ABOVE_GROUND + TARGET_HEIGHT_OFFSET) - LAUNCHER_HEIGHT_ABOVE_GROUND;
            telemetry.addData("Target ELEVATION", "%.1f inches %s", 
                             targetElevationCalc,
                             targetElevationCalc > 0 ? "↑ ABOVE launcher" : "↓ BELOW launcher");
            telemetry.addData("Shot direction", targetElevationCalc > 0 ? "Shooting UPWARD" : "Shooting DOWNWARD");
        } else {
            telemetry.addLine();
            telemetry.addData("⚠️", "No AprilTag Detected");
            telemetry.addData("Tip", "Point camera at AprilTag");
        }
        
        // Calculated parameters
        if (autoAimEnabled && targetTag != null) {
            telemetry.addLine();
            telemetry.addData("───── CALCULATED ─────", "");
            telemetry.addData("Ball Diameter", "%.1f inches", BALL_DIAMETER);
            telemetry.addData("Horizontal Distance", "%.1f inches", targetDistance);
            telemetry.addData("Target Elevation", "%.1f inches %s", targetElevation,
                             targetElevation > 0 ? "(shooting UP)" : "(shooting DOWN)");
            
            telemetry.addLine();
            telemetry.addData("🌈 Trajectory Style", "HIGH ARC");
            telemetry.addData("Arch Boost", "+%.1f° extra angle", ARCH_BOOST_DEGREES);
            telemetry.addData("Launch Angle (absolute)", "%.1f° from horizontal", calculatedAngle);
            double calcRampRelative = calculatedAngle - LAUNCHER_RAMP_ANGLE_DEGREES;
            telemetry.addData("Servo Adjustment", "%.1f° from 40° ramp", calcRampRelative);
            
            // Velocity diagnostics
            telemetry.addLine();
            telemetry.addData("Required Velocity", "%.1f in/s", requiredVelocityRaw);
            if (velocityClamped) {
                telemetry.addData("⚠️ VELOCITY CLAMPED", "%.1f → %.1f in/s", 
                                 requiredVelocityRaw, requiredVelocityClamped);
                if (requiredVelocityRaw > MAX_BALL_VELOCITY) {
                    telemetry.addData("⚠️ WARNING", "Target may be TOO FAR!");
                    telemetry.addData("Suggestion", "Increase MAX_BALL_VELOCITY or move closer");
                }
            } else {
                telemetry.addData("✓ Velocity OK", "Within motor limits");
            }
            
            telemetry.addData("Launch Power", "%.1f%%", calculatedPower * 100);
            telemetry.addData("Est. Velocity", "%.1f in/s (%.1f ft/s)", 
                             requiredVelocityClamped, requiredVelocityClamped / 12.0);
            telemetry.addData("Velocity Range", "%.0f - %.0f in/s", MIN_BALL_VELOCITY, MAX_BALL_VELOCITY);
        }
        
        // Current settings
        telemetry.addLine();
        telemetry.addData("───── CURRENT SETTINGS ─────", "");
        telemetry.addData("Launch Angle (absolute)", "%.1f° from horizontal", targetLaunchAngle);
        double rampRelative = targetLaunchAngle - LAUNCHER_RAMP_ANGLE_DEGREES;
        telemetry.addData("Ramp Relative Angle", "%.1f° from ramp (%.1f° base)", 
                         rampRelative, LAUNCHER_RAMP_ANGLE_DEGREES);
        telemetry.addData("Motor Power", "%.1f%%", currentLauncherPower * 100);
        telemetry.addData("Servo Position", "%.3f", currentServoPosition);
        telemetry.addData("Left Motor", "%.2f", leftLauncherMotor != null ? leftLauncherMotor.getPower() : 0);
        telemetry.addData("Right Motor", "%.2f", rightLauncherMotor != null ? rightLauncherMotor.getPower() : 0);
        
        // Motor velocity info (6000rpm motors)
        if (leftLauncherMotor != null && rightLauncherMotor != null) {
            double leftVelocity = leftLauncherMotor.getVelocity();  // ticks per second
            double rightVelocity = rightLauncherMotor.getVelocity();
            double leftRPM = (leftVelocity / MOTOR_TICKS_PER_REV) * 60.0;
            double rightRPM = (rightVelocity / MOTOR_TICKS_PER_REV) * 60.0;
            telemetry.addData("Left RPM", "%.0f / %.0f", leftRPM, MOTOR_MAX_RPM);
            telemetry.addData("Right RPM", "%.0f / %.0f", rightRPM, MOTOR_MAX_RPM);
        }
        
        // Controls
        telemetry.addLine();
        telemetry.addData("───── CONTROLS ─────", "");
        telemetry.addData("RB", "Shoot");
        telemetry.addData("A", "Toggle Auto-Aim | X: Lock Target");
        telemetry.addData("Y", "Change Target Mode");
        
        if (!autoAimEnabled) {
            telemetry.addData("DPad ↑↓", "Angle | DPad ←→: Power");
        } else {
            telemetry.addData("Mode", "Auto-Aim Active - DPad disabled");
        }
        
        // Status indicators
        telemetry.addLine();
        String statusBar = "";
        statusBar += targetLocked ? "🎯" : "⭕";
        statusBar += " | ";
        statusBar += autoAimEnabled ? "🤖" : "👤";
        statusBar += " | ";
        statusBar += gamepad1.right_bumper ? "🚀" : "⏸️";
        telemetry.addData("Status", statusBar);
        
        telemetry.update();
    }
}

