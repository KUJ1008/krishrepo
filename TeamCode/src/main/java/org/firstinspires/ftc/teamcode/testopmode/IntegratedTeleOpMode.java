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
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Simple Integrated TeleOp Mode with Auto-Aim and Manual Override
 * 
 * This OpMode provides comprehensive robot control with:
 * - Ball Intake with continuous operation (AUTOMATIC)
 * - Ball Launcher with SWITCHABLE auto-aim or manual control
 * - Physics-based ballistics calculations (AUTO MODE)
 * - Manual angle and power adjustments (MANUAL MODE)
 * - Conveyor Belt with continuous operation (AUTOMATIC)
 * - Omni-directional drive
 * 
 * ===== SINGLE GAMEPAD CONTROLS =====
 * 
 * DRIVING:
 * - Left Stick: Drive (forward/back, strafe left/right)
 * - Right Stick X: Turn/rotate robot
 * - Left Bumper: Hold to auto-align with AprilTag (both AUTO-AIM and MANUAL
 * modes)
 * 
 * BALL HANDLING:
 * - Left Trigger: Reverse conveyor servo (analog control, 0-100%)
 * - Right Trigger: Forward conveyor servo (analog control, 0-100%)
 * - Right Bumper: Hold to fire launcher continuously (auto-cycles ball pusher)
 * 
 * SHOOTING MODES (TOGGLE WITH A BUTTON):
 * 
 * AUTO-AIM MODE (Default):
 * - Point camera at AprilTag
 * - Hold LEFT BUMPER to align (turns to face target)
 * - System automatically calculates optimal trajectory
 * - Uses physics-based ballistics for angle and power
 * - Accounts for distance, elevation, and projectile motion
 * - High-arc trajectory (15° boost) for obstacle clearance
 * - Right bumper fires when aligned and locked on target
 * - D-Pad controls disabled in this mode
 * 
 * MANUAL MODE:
 * - D-Pad Up/Down: Adjust launch angle (±5° per press)
 * - D-Pad Left/Right: Adjust launcher power (±5% per press)
 * - Left bumper: Hold to manually align with AprilTag (optional)
 * - Right bumper fires at current manual settings
 * - Full control over angle and power
 * - No AprilTag required
 * 
 * BUTTONS:
 * - A Button: Toggle Auto-Aim / Manual mode
 * - B Button: Toggle intake and conveyor on/off (both at full speed)
 * - Right Bumper: Hold to continuously fire launcher (releases balls one by
 * one)
 * - Y Button: Emergency stop all mechanisms (toggle)
 * 
 * APRILTAG FEATURES (AUTO-AIM MODE):
 * - Continuous AprilTag detection and tracking
 * - Real-time ballistics calculations
 * - Automatic distance and elevation compensation
 * - Visual feedback showing target lock and firing readiness
 * 
 * Hardware Requirements:
 * - Drive Motors: frontLeft, frontRight, backLeft, backRight
 * - Intake Servo: intakeServo (CRServo)
 * - Launcher Motors: leftLauncher, rightLauncher (DcMotorEx for velocity
 * control)
 * - Ball Pusher Servo: ballPusher (Servo - pushes ball into launcher)
 * - Conveyor Servo: conveyorMotor (CRServo)
 * - Angle Servo: angleServo (controls launch angle)
 * - RGB Light Servo: rgbLight (indicates AprilTag detection)
 * - Camera: Webcam 1 (for AprilTag detection)
 * 
 * SETUP NOTES:
 * - Camera mounted at 30° on ramp
 * - Launcher on 30° ramp - servo adjusts angle relative to ramp
 * - Measure and configure LAUNCHER_HEIGHT_ABOVE_GROUND (default: 12 inches)
 * - AprilTag height: 30 inches, Target offset: +15 inches above tag
 */
@Config
@TeleOp(name = "🎮 IntegratedTeleOpMode", group = "Competition")
@Disabled
public class IntegratedTeleOpMode extends LinearOpMode {

    // FTC Dashboard
    private FtcDashboard dashboard;

    // Basic speed constants
    private static final double DRIVE_SPEED = 0.8;
    private static final double MAX_LAUNCHER_SPEED = 1.0;
    private static final double MAX_INTAKE_SPEED = 1.0; // Maximum intake speed (from right trigger)
    private static final double MAX_CONVEYOR_SPEED = 1.0; // Maximum conveyor speed (from left trigger)

    // ==================== BALLISTICS CONFIGURATION ====================

    // Physics Constants
    private static final double GRAVITY = 386.4; // inches/s² (32.2 ft/s² * 12)

    // Launcher Velocity Characteristics (CALIBRATE THESE!)
    private static final double MAX_BALL_VELOCITY = 565.0; // inches/s at full power (~47 ft/s)
    private static final double MIN_BALL_VELOCITY = 150.0; // inches/s at 30% power (~12.5 ft/s)
    private static final double MIN_LAUNCHER_POWER = 0.3;

    // Motor specifications (for RPM calculation)
    private static final double MOTOR_TICKS_PER_REV = 28.0; // Encoder ticks per revolution
    private static final double MOTOR_MAX_RPM = 6000.0; // Maximum motor RPM

    // Trajectory Configuration
    private static final double ARCH_BOOST_DEGREES = 15.0; // Extra angle for parabolic trajectory

    // Servo angle mapping
    private static final double MIN_LAUNCH_ANGLE_DEGREES = 30.0; // Lowest angle
    private static final double MAX_LAUNCH_ANGLE_DEGREES = 66.0; // Highest angle

    // Servo Configuration
    private static final double SERVO_MIN_POSITION = 1.0;
    private static final double SERVO_MAX_POSITION = 0.0;
    private static final double ANGLE_SERVO_DEFAULT_POSITION = 1.0;

    // Manual power adjustment
    private static final double POWER_INCREMENT = 0.05;

    // AprilTag and Target Heights
    private static final double APRILTAG_HEIGHT_ABOVE_GROUND = 30.0; // inches (measured)
    private static final double TARGET_HEIGHT_OFFSET = 15.0; // inches above AprilTag
    private static final double LAUNCHER_HEIGHT_ABOVE_GROUND = 12.0; // inches (MEASURE YOUR ROBOT!)

    // Camera mounting
    private static final double CAMERA_TILT_ANGLE_DEGREES = 30.0; // Camera tilted on ramp
    private static final double CAMERA_TILT_ANGLE_RADIANS = Math.toRadians(CAMERA_TILT_ANGLE_DEGREES);

    // Launcher mounting
    private static final double LAUNCHER_RAMP_ANGLE_DEGREES = 30.0; // Ball launches off 30° ramp
    private static final double LAUNCHER_FORWARD_OFFSET = 0.0; // inches from camera
    private static final double TARGET_HORIZONTAL_OFFSET = 0.0; // inches left/right

    // === HARDWARE COMPONENTS ===
    // Drive system
    private DcMotor frontLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor backRightDrive = null;

    // Ball handling mechanisms
    private CRServo intakeServo = null;
    private DcMotorEx leftLauncherMotor = null;
    private DcMotorEx rightLauncherMotor = null;
    private CRServo conveyorServo = null;

    // Servos
    private Servo rgbLight = null;
    private Servo angleServo = null;
    private Servo ballPusherServo = null;

    // Vision
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagDetection desiredTag = null;
    private static final boolean USE_WEBCAM = true;
    private static final int DESIRED_TAG_ID = -1; // -1 = any tag

    // === STATE VARIABLES ===
    // Emergency stop state
    private boolean emergencyStop = false;

    // Auto-aim control state
    private boolean autoAimEnabled = true; // Start with auto-aim enabled by default

    // Auto-alignment control state
    private boolean autoAlignEnabled = false; // Left bumper activates auto-alignment

    // Auto-alignment constants (PD controller for 435 RPM GoBilda motors)
    private static final double ALIGN_KP = 0.012; // Proportional gain (reduced to minimize oscillation)
    private static final double ALIGN_KD = 0.025; // Derivative gain (increased for stronger damping)
    private static final double ALIGN_DEADBAND = 3.5; // Stop adjusting within this range (degrees) - wider for settling
    private static final double ALIGN_TOLERANCE = 4.0; // Alignment success threshold (degrees)
    private static final double ALIGN_MAX_TURN_POWER = 0.25; // Maximum turn power (reduced for smoother motion)
    private static final double ALIGN_MIN_TURN_POWER = 0.05; // Minimum turn power (reduced for gentler corrections)

    // PD controller state variables
    private double lastBearingError = 0.0;
    private long lastAlignmentTime = 0;

    // Manual control values
    private double currentLauncherPower = MIN_LAUNCHER_POWER + 0.4; // Default manual power (70%)
    private double currentLauncherServoPosition = ANGLE_SERVO_DEFAULT_POSITION;
    private double targetLaunchAngle = 45.0; // Default manual launch angle (degrees)

    // Calculated ballistics values (for auto-aim mode)
    private double calculatedPower = 0.0;
    private double calculatedAngle = 0.0;
    private double targetDistance = 0.0;
    private double targetElevation = 0.0;
    private double requiredVelocity = 0.0;
    private boolean canHitTarget = false;

    // RGB Light positions (for AprilTag detection indication)
    private static final double LIGHT_OFF = 0.0;
    private static final double LIGHT_ON = 0.347; // Yellow light indicates AprilTag detected

    // Ball Pusher positions and timing
    private static final double PUSHER_REST_POSITION = 0.8; // Starting/rest position
    private static final double PUSHER_PUSH_POSITION = 0.2; // Engaged position (adjust as needed)

    // Servo timing calculation based on 40 RPM servo speed:
    // - 40 RPM = 1500ms per full revolution (60/40 * 1000)
    // - Movement range: |0.5 - 0.2| = 0.3 of full range
    // - Required time: 1500ms * 0.3 = 450ms
    private static final long PUSHER_MOVE_TIME_MS = 450; // Time for servo to physically move (based on 40 RPM)

    private static final double TARGET_RPM_PERCENTAGE = 0.70; // 70% of target RPM to consider "ready" (lowered from
                                                              // 90%)
    private static final long SPINUP_TIMEOUT_MS = 2000; // Maximum time to wait for motors to reach speed (2 seconds)

    // Previous button states for edge detection
    private boolean prevA = false;
    private boolean prevB = false;
    private boolean prevY = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;

    // Toggle state for intake and conveyor
    private boolean intakeConveyorToggle = false;

    // Ball pusher state machine
    private enum PusherState {
        IDLE,
        SPINNING_UP,
        PUSHING,
        WAITING_AT_PUSH,
        RETURNING,
        WAITING_AT_REST
    }

    private PusherState pusherState = PusherState.IDLE;
    private long spinupStartTime = 0;
    private long positionWaitStartTime = 0;

    // Loop timing variables
    private long lastLoopTime = 0;
    private long loopInterval = 0;

    @Override
    public void runOpMode() {
        // Initialize FTC Dashboard
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        telemetry.addData("Status", "Initializing hardware...");
        telemetry.update();

        // Initialize all hardware
        initializeHardware();

        // Initialize AprilTag vision
        initAprilTag();

        // Display startup information
        displayStartupInfo();

        // Wait for driver to press START
        waitForStart();

        // Stream camera to Dashboard
        if (visionPortal != null) {
            dashboard.startCameraStream(visionPortal, 0);
        }

        telemetry.addData("Status", "Running!");
        telemetry.update();

        // Initialize loop timing
        lastLoopTime = System.nanoTime();

        // Main control loop
        while (opModeIsActive()) {
            // Calculate loop interval
            long currentTime = System.nanoTime();
            loopInterval = (currentTime - lastLoopTime) / 1000000; // Convert to milliseconds
            lastLoopTime = currentTime;

            // Handle all controls
            handleControls();

            // Update all systems
            updateAprilTagDetection();
            updateRGBLight();

            // Calculate shooting parameters (always enabled)
            if (desiredTag != null) {
                calculateShootingParameters();
            }

            updateAllMechanisms();

            // Update telemetry
            updateTelemetry();

            sleep(20); // Small delay for system stability
        }

        // Cleanup when opmode ends
        cleanup();
    }

    /**
     * Initialize all hardware components
     */
    private void initializeHardware() {
        try {
            // Initialize drive motors
            frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeft");
            frontRightDrive = hardwareMap.get(DcMotor.class, "frontRight");
            backLeftDrive = hardwareMap.get(DcMotor.class, "backLeft");
            backRightDrive = hardwareMap.get(DcMotor.class, "backRight");

            // Set drive motor directions
            frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
            backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
            frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
            backRightDrive.setDirection(DcMotor.Direction.FORWARD);

            // Set drive motors to run without encoders for direct control
            frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

            // Set zero power behavior
            frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            // Drive motors failed to initialize - critical error
            telemetry.addData("✗ Drive Motors", "ERROR: " + e.getMessage());
        }

        try {
            // Initialize intake servo (CRServo)
            intakeServo = hardwareMap.get(CRServo.class, "intakeServo");
            intakeServo.setDirection(CRServo.Direction.REVERSE);
        } catch (Exception e) {
            // Non-critical - continue without intake
        }

        try {
            // Initialize launcher motors
            leftLauncherMotor = hardwareMap.get(DcMotorEx.class, "leftLauncher");
            rightLauncherMotor = hardwareMap.get(DcMotorEx.class, "rightLauncher");
            leftLauncherMotor.setDirection(DcMotor.Direction.FORWARD);
            rightLauncherMotor.setDirection(DcMotor.Direction.REVERSE);
            leftLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leftLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            leftLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        } catch (Exception e) {
            // Non-critical - continue without launchers
        }

        try {
            // Initialize conveyor servo (CRServo)
            conveyorServo = hardwareMap.get(CRServo.class, "conveyorServo");
            conveyorServo.setDirection(CRServo.Direction.FORWARD);
        } catch (Exception e) {
            // Non-critical - continue without conveyor
        }

        try {
            // Initialize RGB light
            rgbLight = hardwareMap.get(Servo.class, "rgbLight");
            rgbLight.setPosition(LIGHT_OFF);
        } catch (Exception e) {
            // Non-critical - continue without RGB light
        }

        try {
            // Initialize angle servo (position controlled by auto-aim)
            angleServo = hardwareMap.get(Servo.class, "angleServo");
        } catch (Exception e) {
            // Non-critical - continue without angle servo
        }

        try {
            // Initialize ball pusher servo
            ballPusherServo = hardwareMap.get(Servo.class, "ballPusherServo");
            ballPusherServo.setPosition(PUSHER_REST_POSITION);
        } catch (Exception e) {
            // Non-critical - continue without ball pusher
        }

        sleep(500); // Give hardware time to initialize
    }

    /**
     * Initialize AprilTag processor and vision portal
     */
    private void initAprilTag() {
        try {
            aprilTag = new AprilTagProcessor.Builder()
                    .setDrawAxes(true)
                    .setDrawCubeProjection(true)
                    .setDrawTagOutline(true)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setLensIntrinsics(622.001, 622.001, 319.803, 241.251)
                    .build();
            aprilTag.setDecimation(2);

            if (USE_WEBCAM) {
                visionPortal = new VisionPortal.Builder()
                        .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                        .setCameraResolution(new Size(640, 480))
                        .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                        .addProcessor(aprilTag)
                        .build();

                setManualExposure(6, 250);
            }

            // Don't update telemetry here - let displayStartupInfo() handle it
        } catch (Exception e) {
            telemetry.addData("✗ AprilTag Vision", "ERROR: " + e.getMessage());
            telemetry.update();
        }
    }

    /**
     * Handle all controls using single gamepad (Gamepad 1)
     */
    private void handleControls() {
        // Get current button states
        boolean currentA = gamepad1.a;
        boolean currentB = gamepad1.b;
        boolean currentY = gamepad1.y;
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentDpadRight = gamepad1.dpad_right;

        // Toggle auto-aim mode with A button
        if (currentA && !prevA) {
            autoAimEnabled = !autoAimEnabled;
        }

        // Toggle intake and conveyor with B button
        if (currentB && !prevB) {
            intakeConveyorToggle = !intakeConveyorToggle;
        }

        // Emergency stop with Y button (toggle)
        if (currentY && !prevY) {
            emergencyStop = !emergencyStop;
        }

        // Manual adjustments (only when auto-aim is disabled)
        if (!autoAimEnabled) {
            // Manual angle adjustments
            if (currentDpadUp && !prevDpadUp) {
                adjustAngle(5.0); // Increase angle by 5 degrees
            }
            if (currentDpadDown && !prevDpadDown) {
                adjustAngle(-5.0); // Decrease angle by 5 degrees
            }

            // Manual power adjustments
            if (currentDpadRight && !prevDpadRight) {
                adjustPower(POWER_INCREMENT);
            }
            if (currentDpadLeft && !prevDpadLeft) {
                adjustPower(-POWER_INCREMENT);
            }
        }

        // Update previous button states
        prevA = currentA;
        prevB = currentB;
        prevY = currentY;
        prevDpadUp = currentDpadUp;
        prevDpadDown = currentDpadDown;
        prevDpadLeft = currentDpadLeft;
        prevDpadRight = currentDpadRight;

        // === AUTO-ALIGNMENT ===
        // Left bumper activates/deactivates auto-alignment in both modes
        if (gamepad1.left_bumper && desiredTag != null) {
            // Left bumper held and AprilTag detected: enable alignment
            autoAlignEnabled = true;
        } else {
            // Left bumper released or no AprilTag: disable alignment
            autoAlignEnabled = false;
        }

        // === DRIVING ===
        double drive = -gamepad1.left_stick_y * DRIVE_SPEED;
        double strafe = -gamepad1.left_stick_x * DRIVE_SPEED;
        double turn = -gamepad1.right_stick_x * DRIVE_SPEED * 0.8; // Slightly slower turn

        // Apply auto-alignment if enabled and AprilTag detected (PD controller with
        // deadband)
        if (autoAlignEnabled && desiredTag != null) {
            // Get bearing error (angle to turn to face the tag)
            double bearingError = desiredTag.ftcPose.bearing;

            // Check if within deadband - if so, stop adjusting to prevent oscillation
            if (Math.abs(bearingError) <= ALIGN_DEADBAND) {
                // Within deadband - no correction needed
                lastBearingError = bearingError;
                lastAlignmentTime = System.nanoTime();
            } else {
                // Outside deadband - apply PD control

                // Calculate derivative (rate of change of error)
                long currentTime = System.nanoTime();
                double deltaTime = (currentTime - lastAlignmentTime) / 1e9; // Convert to seconds
                double derivative = 0.0;

                if (lastAlignmentTime != 0 && deltaTime > 0.001 && deltaTime < 0.5) {
                    // Calculate rate of change (positive = error increasing, negative = error
                    // decreasing)
                    derivative = (bearingError - lastBearingError) / deltaTime;
                }

                // PD Controller: correction = Kp * error + Kd * derivative
                // Positive bearing = tag is to the right, need to turn right (positive turn)
                double turnCorrection = (ALIGN_KP * bearingError) + (ALIGN_KD * derivative);

                // Apply minimum threshold to overcome static friction
                if (Math.abs(turnCorrection) > 0 && Math.abs(turnCorrection) < ALIGN_MIN_TURN_POWER) {
                    turnCorrection = Math.copySign(ALIGN_MIN_TURN_POWER, turnCorrection);
                }

                // Limit correction power
                turnCorrection = Range.clip(turnCorrection, -ALIGN_MAX_TURN_POWER, ALIGN_MAX_TURN_POWER);

                // Apply correction (blend with manual control)
                turn += turnCorrection;

                // Update state for next iteration
                lastBearingError = bearingError;
                lastAlignmentTime = currentTime;
            }
        } else if (!autoAlignEnabled || desiredTag == null) {
            // Reset PD controller state when not aligning
            lastBearingError = 0.0;
            lastAlignmentTime = 0;
        }

        moveRobot(drive, strafe, turn);
    }

    /**
     * Update all mechanisms based on current controls and state
     */
    private void updateAllMechanisms() {
        if (emergencyStop) {
            // Emergency stop - halt everything
            if (intakeServo != null)
                intakeServo.setPower(0);
            if (leftLauncherMotor != null)
                leftLauncherMotor.setPower(0);
            if (rightLauncherMotor != null)
                rightLauncherMotor.setPower(0);
            if (conveyorServo != null)
                conveyorServo.setPower(0);
            return;
        }

        // === INTAKE CONTROL ===
        // Intake controlled by B button toggle
        if (intakeServo != null) {
            double intakePower;
            if (intakeConveyorToggle) {
                // B button toggle is ON - run at full speed
                intakePower = MAX_INTAKE_SPEED;
            } else {
                // B button toggle is OFF - intake stopped
                intakePower = 0;
            }
            intakeServo.setPower(intakePower);
        }

        // === CONVEYOR CONTROL ===
        // Conveyor controlled by B button toggle OR triggers (left=reverse,
        // right=forward)
        if (conveyorServo != null) {
            double conveyorPower;
            if (intakeConveyorToggle) {
                // B button toggle is ON - run at full speed forward
                conveyorPower = MAX_CONVEYOR_SPEED;
            } else {
                // B button toggle is OFF - use trigger control (right=forward, left=reverse)
                double forwardPower = gamepad1.right_trigger * MAX_CONVEYOR_SPEED;
                double reversePower = gamepad1.left_trigger * MAX_CONVEYOR_SPEED;
                conveyorPower = forwardPower - reversePower;
            }
            conveyorServo.setPower(conveyorPower);
        }

        // === LAUNCHER CONTROL WITH BALL PUSHER ===
        // Right bumper = continuous fire launcher
        boolean currentRightBumper = gamepad1.right_bumper;

        if (leftLauncherMotor != null && rightLauncherMotor != null && ballPusherServo != null) {
            // Determine target launcher power
            double targetLauncherPower = 0.0;
            if (autoAimEnabled && canHitTarget) {
                targetLauncherPower = calculatedPower;
            } else if (!autoAimEnabled) {
                targetLauncherPower = currentLauncherPower;
            }

            // If button released, go back to idle
            if (!currentRightBumper && pusherState != PusherState.IDLE) {
                pusherState = PusherState.IDLE;
                leftLauncherMotor.setPower(0);
                rightLauncherMotor.setPower(0);
                ballPusherServo.setPosition(PUSHER_REST_POSITION);
            }

            // State machine for continuous ball pusher cycling
            switch (pusherState) {
                case IDLE:
                    // Check for button press to start sequence
                    if (currentRightBumper && targetLauncherPower > 0) {
                        // Start spinning up the launcher
                        pusherState = PusherState.SPINNING_UP;
                        spinupStartTime = System.currentTimeMillis();
                        leftLauncherMotor.setPower(targetLauncherPower);
                        rightLauncherMotor.setPower(targetLauncherPower);
                        ballPusherServo.setPosition(PUSHER_REST_POSITION);
                    } else {
                        // Keep motors off when idle
                        leftLauncherMotor.setPower(0);
                        rightLauncherMotor.setPower(0);
                        ballPusherServo.setPosition(PUSHER_REST_POSITION);
                    }
                    break;

                case SPINNING_UP:
                    // Keep motors spinning at target power
                    leftLauncherMotor.setPower(targetLauncherPower);
                    rightLauncherMotor.setPower(targetLauncherPower);
                    ballPusherServo.setPosition(PUSHER_REST_POSITION);

                    // Check if motors are at speed OR timeout reached
                    long spinupTime = System.currentTimeMillis() - spinupStartTime;
                    boolean atSpeed = isLauncherAtSpeed(targetLauncherPower);
                    boolean timedOut = spinupTime >= SPINUP_TIMEOUT_MS;

                    if (atSpeed || timedOut) {
                        // Motors are at speed (or timeout), engage pusher
                        pusherState = PusherState.PUSHING;
                        ballPusherServo.setPosition(PUSHER_PUSH_POSITION);
                    }
                    break;

                case PUSHING:
                    // Move servo to push position
                    leftLauncherMotor.setPower(targetLauncherPower);
                    rightLauncherMotor.setPower(targetLauncherPower);
                    ballPusherServo.setPosition(PUSHER_PUSH_POSITION);

                    // Transition to waiting state
                    pusherState = PusherState.WAITING_AT_PUSH;
                    positionWaitStartTime = System.currentTimeMillis();
                    break;

                case WAITING_AT_PUSH:
                    // Keep motors running while waiting for servo to physically reach push position
                    leftLauncherMotor.setPower(targetLauncherPower);
                    rightLauncherMotor.setPower(targetLauncherPower);
                    ballPusherServo.setPosition(PUSHER_PUSH_POSITION);

                    // Check if enough time has elapsed for servo to reach position
                    long pushWaitTime = System.currentTimeMillis() - positionWaitStartTime;
                    if (pushWaitTime >= PUSHER_MOVE_TIME_MS) {
                        // Servo should have physically reached push position, now return to rest
                        pusherState = PusherState.RETURNING;
                    }
                    break;

                case RETURNING:
                    // Move servo to rest position
                    leftLauncherMotor.setPower(targetLauncherPower);
                    rightLauncherMotor.setPower(targetLauncherPower);
                    ballPusherServo.setPosition(PUSHER_REST_POSITION);

                    // Transition to waiting state
                    pusherState = PusherState.WAITING_AT_REST;
                    positionWaitStartTime = System.currentTimeMillis();
                    break;

                case WAITING_AT_REST:
                    // Keep motors running while waiting for servo to physically return
                    leftLauncherMotor.setPower(targetLauncherPower);
                    rightLauncherMotor.setPower(targetLauncherPower);
                    ballPusherServo.setPosition(PUSHER_REST_POSITION);

                    // Check if enough time has elapsed for servo to reach rest position
                    long restWaitTime = System.currentTimeMillis() - positionWaitStartTime;
                    if (restWaitTime >= PUSHER_MOVE_TIME_MS) {
                        // Servo should have physically reached rest position
                        // If button still held, cycle back to pushing (check speed first)
                        if (currentRightBumper && targetLauncherPower > 0) {
                            // Check if still at speed, if so push again
                            if (isLauncherAtSpeed(targetLauncherPower)) {
                                pusherState = PusherState.PUSHING;
                            } else {
                                // Need to spin back up
                                pusherState = PusherState.SPINNING_UP;
                                spinupStartTime = System.currentTimeMillis();
                            }
                        } else {
                            // Button released, go to idle
                            pusherState = PusherState.IDLE;
                        }
                    }
                    break;
            }
        } else if (leftLauncherMotor != null && rightLauncherMotor != null) {
            // Fallback if ball pusher not available - use old behavior
            if (gamepad1.right_bumper) {
                double launcherPower;
                if (autoAimEnabled && canHitTarget) {
                    launcherPower = calculatedPower;
                } else if (!autoAimEnabled) {
                    launcherPower = currentLauncherPower;
                } else {
                    launcherPower = 0;
                }

                leftLauncherMotor.setPower(launcherPower);
                rightLauncherMotor.setPower(launcherPower);
            } else {
                leftLauncherMotor.setPower(0);
                rightLauncherMotor.setPower(0);
            }
        }

        // === ANGLE SERVO CONTROL ===
        // Apply calculated angle (auto-aim) or manual angle
        if (angleServo != null) {
            double angleToUse;

            if (autoAimEnabled && desiredTag != null && canHitTarget) {
                // Use calculated angle from auto-aim
                angleToUse = calculatedAngle;
            } else {
                // Use manual angle
                angleToUse = targetLaunchAngle;
            }

            // Convert absolute launch angle to ramp-relative angle for servo
            // MIN_LAUNCH_ANGLE (30°) - RAMP (30°) = 0° relative
            // MAX_LAUNCH_ANGLE (66°) - RAMP (30°) = 36° relative
            double rampRelativeAngle = angleToUse - LAUNCHER_RAMP_ANGLE_DEGREES;
            double minRelativeAngle = MIN_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;
            double maxRelativeAngle = MAX_LAUNCH_ANGLE_DEGREES - LAUNCHER_RAMP_ANGLE_DEGREES;

            // Calculate angle ratio (0.0 at min angle, 1.0 at max angle)
            double angleRatio = (rampRelativeAngle - minRelativeAngle) / (maxRelativeAngle - minRelativeAngle);

            // Map to inverted servo range: MIN=1.0 (low angle) → MAX=0.0 (high angle)
            currentLauncherServoPosition = SERVO_MIN_POSITION - angleRatio * (SERVO_MIN_POSITION - SERVO_MAX_POSITION);
            currentLauncherServoPosition = Range.clip(currentLauncherServoPosition, SERVO_MAX_POSITION,
                    SERVO_MIN_POSITION);

            angleServo.setPosition(currentLauncherServoPosition);
        }
    }

    /**
     * Update AprilTag detection
     */
    private void updateAprilTagDetection() {
        if (aprilTag == null)
            return;

        // Try to find an AprilTag
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        desiredTag = null;

        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null) {
                if ((DESIRED_TAG_ID < 0) || (detection.id == DESIRED_TAG_ID)) {
                    desiredTag = detection;
                    break;
                }
            }
        }
    }

    /**
     * Update RGB light based on AprilTag detection
     * Turns on (yellow) when AprilTag is detected, off when not detected
     */
    private void updateRGBLight() {
        if (rgbLight == null)
            return;

        if (desiredTag != null) {
            // AprilTag detected - turn on light
            rgbLight.setPosition(LIGHT_ON);
        } else {
            // No AprilTag - turn off light
            rgbLight.setPosition(LIGHT_OFF);
        }
    }

    /**
     * Calculate optimal shooting parameters based on AprilTag detection
     * Uses projectile motion physics to determine launch angle and velocity
     */
    private void calculateShootingParameters() {
        if (desiredTag == null) {
            canHitTarget = false;
            return;
        }

        // Get AprilTag pose in camera frame
        // FTC coordinate system: X = lateral (left/right), Y = forward, Z = upward
        double cameraX = desiredTag.ftcPose.x; // Lateral (left/right) in camera frame
        double cameraY = desiredTag.ftcPose.y; // Forward (distance) in camera frame

        // Transform camera Y to horizontal distance (camera tilted 30°)
        double cosAngle = Math.cos(CAMERA_TILT_ANGLE_RADIANS);
        double robotY = cameraY * cosAngle; // Horizontal distance to target
        double robotX = cameraX; // Lateral unchanged

        // Apply offsets
        double targetX = robotX + TARGET_HORIZONTAL_OFFSET;
        double targetY = robotY + LAUNCHER_FORWARD_OFFSET;

        // Calculate target elevation using known absolute heights
        double knownElevation = APRILTAG_HEIGHT_ABOVE_GROUND - LAUNCHER_HEIGHT_ABOVE_GROUND;
        double targetZ = knownElevation + TARGET_HEIGHT_OFFSET;

        // Calculate horizontal distance (forward Y distance primarily, with lateral X
        // offset)
        targetDistance = Math.sqrt(targetX * targetX + targetY * targetY);
        targetElevation = targetZ;

        // Calculate launch angle with arch boost
        double angleRadians;

        if (Math.abs(targetElevation) < 1.0) {
            // Near level shot - use high angle for arch
            angleRadians = Math.toRadians(40.0 + ARCH_BOOST_DEGREES);
        } else if (targetElevation > 0) {
            // Shooting upward - use steep angle for high arc
            double elevationRatio = targetElevation / targetDistance;
            double baseAngle = CAMERA_TILT_ANGLE_DEGREES + elevationRatio * 15.0;
            angleRadians = Math.toRadians(baseAngle + ARCH_BOOST_DEGREES);
        } else {
            // Shooting downward
            angleRadians = Math.toRadians(45.0 + ARCH_BOOST_DEGREES - (targetElevation / targetDistance) * 10.0);
        }

        // Calculate required velocity
        double cosTheta = Math.cos(angleRadians);
        double numerator = GRAVITY * targetDistance * targetDistance;
        double denominator = 2.0 * cosTheta * cosTheta * (targetDistance * Math.tan(angleRadians) - targetElevation);

        if (denominator > 0) {
            requiredVelocity = Math.sqrt(numerator / denominator);
        } else {
            // Fallback formula
            requiredVelocity = Math.sqrt(targetDistance * GRAVITY / Math.sin(2.0 * angleRadians));
        }

        // Check if velocity is achievable
        if (requiredVelocity < MIN_BALL_VELOCITY || requiredVelocity > MAX_BALL_VELOCITY) {
            canHitTarget = false;
            requiredVelocity = Range.clip(requiredVelocity, MIN_BALL_VELOCITY, MAX_BALL_VELOCITY);
        } else {
            canHitTarget = true;
        }

        // Convert velocity to motor power
        calculatedPower = (requiredVelocity - MIN_BALL_VELOCITY) / (MAX_BALL_VELOCITY - MIN_BALL_VELOCITY);
        calculatedPower = calculatedPower * (MAX_LAUNCHER_SPEED - MIN_LAUNCHER_POWER) + MIN_LAUNCHER_POWER;

        // Apply power boost for energy losses and high arc
        double powerBoost = 1.35; // Base 35% boost
        if (ARCH_BOOST_DEGREES > 0) {
            powerBoost += (ARCH_BOOST_DEGREES * 0.01); // Extra boost for arch
        }
        calculatedPower *= powerBoost;
        calculatedPower = Range.clip(calculatedPower, MIN_LAUNCHER_POWER, MAX_LAUNCHER_SPEED);

        // Convert angle to degrees
        calculatedAngle = Math.toDegrees(angleRadians);
        calculatedAngle = Range.clip(calculatedAngle, MIN_LAUNCH_ANGLE_DEGREES, MAX_LAUNCH_ANGLE_DEGREES);
    }

    /**
     * Check if launcher motors are at target speed
     * 
     * @param targetPower The target power level (0.0 to 1.0)
     * @return true if both motors are at or above target percentage of RPM
     */
    private boolean isLauncherAtSpeed(double targetPower) {
        if (leftLauncherMotor == null || rightLauncherMotor == null) {
            return false;
        }

        // If target power is too low, consider it "at speed"
        if (targetPower < 0.1) {
            return true;
        }

        // Calculate target RPM based on power
        double targetRPM = targetPower * MOTOR_MAX_RPM;
        double thresholdRPM = targetRPM * TARGET_RPM_PERCENTAGE;

        // Get current RPM for both motors (use absolute value in case of sign issues)
        double leftVelocity = leftLauncherMotor.getVelocity(); // ticks per second
        double rightVelocity = rightLauncherMotor.getVelocity();
        double leftRPM = Math.abs((leftVelocity / MOTOR_TICKS_PER_REV) * 60.0);
        double rightRPM = Math.abs((rightVelocity / MOTOR_TICKS_PER_REV) * 60.0);

        // Check if both motors are at speed
        return (leftRPM >= thresholdRPM && rightRPM >= thresholdRPM);
    }

    /**
     * Manually adjust launch angle (absolute angle from horizontal)
     * Automatically converts to ramp-relative servo position
     */
    private void adjustAngle(double deltaAngle) {
        targetLaunchAngle += deltaAngle;
        targetLaunchAngle = Range.clip(targetLaunchAngle, MIN_LAUNCH_ANGLE_DEGREES, MAX_LAUNCH_ANGLE_DEGREES);
    }

    /**
     * Manually adjust launcher power
     */
    private void adjustPower(double deltaPower) {
        currentLauncherPower += deltaPower;
        currentLauncherPower = Range.clip(currentLauncherPower, MIN_LAUNCHER_POWER, MAX_LAUNCHER_SPEED);
    }

    /**
     * Move robot according to desired axes motions
     */
    public void moveRobot(double x, double y, double yaw) {
        double frontLeftPower = x - y - yaw;
        double frontRightPower = x + y + yaw;
        double backLeftPower = x + y - yaw;
        double backRightPower = x - y + yaw;

        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        if (frontLeftDrive != null)
            frontLeftDrive.setPower(frontLeftPower);
        if (frontRightDrive != null)
            frontRightDrive.setPower(frontRightPower);
        if (backLeftDrive != null)
            backLeftDrive.setPower(backLeftPower);
        if (backRightDrive != null)
            backRightDrive.setPower(backRightPower);
    }

    /**
     * Update telemetry with system status
     */
    private void updateTelemetry() {
        telemetry.addData("═══ SYSTEM STATUS ═══", "");

        // Loop timing
        double loopFrequency = loopInterval > 0 ? 1000.0 / loopInterval : 0;
        telemetry.addData("⏱️ Loop Time", "%d ms (%.1f Hz)", loopInterval, loopFrequency);

        if (emergencyStop) {
            telemetry.addData("⚠️ EMERGENCY STOP", "ACTIVE - Press Y to resume");
            telemetry.addLine();
        }

        // Drive status
        telemetry.addData("🚗 Drive Mode", "Manual Control");
        telemetry.addData("Drive Speed", "%.0f%%", DRIVE_SPEED * 100);

        // Auto-alignment status
        if (autoAlignEnabled && desiredTag != null) {
            double bearingError = desiredTag.ftcPose.bearing;
            boolean bearingAligned = Math.abs(bearingError) < ALIGN_TOLERANCE;
            boolean inDeadband = Math.abs(bearingError) <= ALIGN_DEADBAND;

            String alignMode = autoAimEnabled ? "AUTO" : "MANUAL";
            String status = inDeadband ? "In Deadband (stable)" : "PD Correcting";
            telemetry.addData("🎯 Auto-Align", "ACTIVE (%s) - %s", alignMode, status);
            telemetry.addData("  Bearing Error", "%.1f° %s", bearingError,
                    bearingAligned ? "✓" : "↻");
            if (bearingAligned) {
                telemetry.addData("  Status", "✓ ALIGNED! Ready to shoot");
            }
        } else if (autoAlignEnabled && desiredTag == null) {
            telemetry.addData("🎯 Auto-Align", "WAITING - No AprilTag");
        } else if (autoAimEnabled && desiredTag == null) {
            telemetry.addData("🎯 Auto-Align", "WAITING - Searching for target...");
        }

        telemetry.addLine();

        // Ball handling status
        telemetry.addData("═══ BALL HANDLING ═══", "");

        // Intake
        if (intakeServo != null) {
            double intakePowerDisplay = intakeServo.getPower();
            String intakeStatus = intakePowerDisplay > 0.05 ? "RUNNING" : "STOPPED";
            String intakeControl = intakeConveyorToggle ? "B-Toggle" : "Off";
            telemetry.addData(String.format("📥 Intake (%s)", intakeControl), "%s (%.0f%%)", intakeStatus,
                    Math.abs(intakePowerDisplay * 100));
        } else {
            telemetry.addData("📥 Intake", "N/A - Device not found");
        }

        // Conveyor
        if (conveyorServo != null) {
            double conveyorPowerDisplay = conveyorServo.getPower();
            String conveyorStatus;
            if (conveyorPowerDisplay > 0.05) {
                conveyorStatus = "FORWARD";
            } else if (conveyorPowerDisplay < -0.05) {
                conveyorStatus = "REVERSE";
            } else {
                conveyorStatus = "STOPPED";
            }
            String conveyorControl = intakeConveyorToggle ? "B-Toggle" : "RT/LT";
            telemetry.addData(String.format("🔄 Conveyor (%s)", conveyorControl), "%s (%.0f%%)", conveyorStatus,
                    Math.abs(conveyorPowerDisplay * 100));
        } else {
            telemetry.addData("🔄 Conveyor", "N/A - Device not found");
        }

        // Launcher
        if (leftLauncherMotor != null && rightLauncherMotor != null) {
            double launcherPowerDisplay = leftLauncherMotor.getPower();
            String launcherStatus = launcherPowerDisplay > 0.1 ? "FIRING"
                    : canHitTarget ? "READY (LOCKED)" : "SEARCHING";
            telemetry.addData("🚀 Launcher", "%s (%.0f%%)", launcherStatus, launcherPowerDisplay * 100);

            // Calculate and display motor RPM
            double leftVelocity = leftLauncherMotor.getVelocity(); // ticks per second
            double rightVelocity = rightLauncherMotor.getVelocity();
            double leftRPM = Math.abs((leftVelocity / MOTOR_TICKS_PER_REV) * 60.0);
            double rightRPM = Math.abs((rightVelocity / MOTOR_TICKS_PER_REV) * 60.0);

            // Determine target launcher power for speed check
            double displayTargetPower = 0.0;
            if (autoAimEnabled && canHitTarget) {
                displayTargetPower = calculatedPower;
            } else if (!autoAimEnabled) {
                displayTargetPower = currentLauncherPower;
            }
            double targetRPM = displayTargetPower * MOTOR_MAX_RPM;
            boolean atSpeed = isLauncherAtSpeed(displayTargetPower);
            String speedIndicator = atSpeed ? "✓" : "...";

            telemetry.addData("  Left Motor", "%.0f RPM (target: %.0f) %s", leftRPM, targetRPM, speedIndicator);
            telemetry.addData("  Right Motor", "%.0f RPM (target: %.0f) %s", rightRPM, targetRPM, speedIndicator);

            // Ball Pusher status
            if (ballPusherServo != null) {
                String pusherStatusText;
                double currentPos = ballPusherServo.getPosition();

                switch (pusherState) {
                    case IDLE:
                        pusherStatusText = "Ready";
                        break;
                    case SPINNING_UP:
                        long elapsed = System.currentTimeMillis() - spinupStartTime;
                        pusherStatusText = atSpeed ? "At speed!" : String.format("Spinning up... (%dms)", elapsed);
                        break;
                    case PUSHING:
                        pusherStatusText = "Moving to PUSH";
                        break;
                    case WAITING_AT_PUSH:
                        long waitElapsed = System.currentTimeMillis() - positionWaitStartTime;
                        long remaining = PUSHER_MOVE_TIME_MS - waitElapsed;
                        pusherStatusText = remaining > 0
                                ? String.format("At PUSH (%dms / %dms)", waitElapsed, PUSHER_MOVE_TIME_MS)
                                : "AT PUSH - Complete!";
                        break;
                    case RETURNING:
                        pusherStatusText = "Moving to REST";
                        break;
                    case WAITING_AT_REST:
                        long restWaitElapsed = System.currentTimeMillis() - positionWaitStartTime;
                        long restRemaining = PUSHER_MOVE_TIME_MS - restWaitElapsed;
                        pusherStatusText = restRemaining > 0
                                ? String.format("At REST (%dms / %dms)", restWaitElapsed, PUSHER_MOVE_TIME_MS)
                                : "AT REST - Complete!";
                        break;
                    default:
                        pusherStatusText = "Unknown";
                }

                telemetry.addData("  Ball Pusher", "%s", pusherStatusText);
                telemetry.addData("    Position", "%.3f (cmd: %.3f)", currentPos,
                        (pusherState == PusherState.WAITING_AT_PUSH || pusherState == PusherState.PUSHING)
                                ? PUSHER_PUSH_POSITION
                                : PUSHER_REST_POSITION);

                // Debug: Show speed check details
                if (pusherState == PusherState.SPINNING_UP && displayTargetPower > 0) {
                    double thresholdRPM = displayTargetPower * MOTOR_MAX_RPM * TARGET_RPM_PERCENTAGE;
                    telemetry.addData("  Speed Check", "Need %.0f RPM (%.0f%% of target)",
                            thresholdRPM, TARGET_RPM_PERCENTAGE * 100);
                }
            }
        } else {
            telemetry.addData("🚀 Launcher", "N/A - Device not found");
        }

        telemetry.addLine();

        // Shooting parameters section (for debugging)
        telemetry.addData("═══ SHOOTING PARAMETERS ═══", "");

        // Current mode
        telemetry.addData("Active Mode", autoAimEnabled ? "AUTO-AIM" : "MANUAL");

        // Auto-aim calculated values
        telemetry.addData("─── Auto-Aim Values ───", "");
        telemetry.addData("  Calc. Angle", "%.2f°", calculatedAngle);
        telemetry.addData("  Calc. Power", "%.1f%% (%.3f)", calculatedPower * 100, calculatedPower);
        telemetry.addData("  Req. Velocity", "%.1f in/s", requiredVelocity);
        telemetry.addData("  Target Distance", "%.2f inches", targetDistance);
        telemetry.addData("  Target Elevation", "%.2f inches", targetElevation);
        telemetry.addData("  Can Hit Target", canHitTarget ? "✓ YES" : "✗ NO");

        // Manual control values
        telemetry.addData("─── Manual Values ───", "");
        telemetry.addData("  Manual Angle", "%.2f°", targetLaunchAngle);
        telemetry.addData("  Manual Power", "%.1f%% (%.3f)", currentLauncherPower * 100, currentLauncherPower);
        telemetry.addData("  Servo Position", "%.3f", currentLauncherServoPosition);

        // Currently active values
        double activeAngle = (autoAimEnabled && desiredTag != null && canHitTarget) ? calculatedAngle
                : targetLaunchAngle;
        double activePower = (autoAimEnabled && canHitTarget) ? calculatedPower : currentLauncherPower;
        telemetry.addData("─── Active Values ───", "");
        telemetry.addData("  Active Angle", "%.2f°", activeAngle);
        telemetry.addData("  Active Power", "%.1f%% (%.3f)", activePower * 100, activePower);
        telemetry.addData("  Ramp Relative", "%.2f° from %.0f° ramp",
                activeAngle - LAUNCHER_RAMP_ANGLE_DEGREES, LAUNCHER_RAMP_ANGLE_DEGREES);

        // Physics constants (for reference)
        telemetry.addData("─── Physics Config ───", "");
        telemetry.addData("  Arch Boost", "%.1f°", ARCH_BOOST_DEGREES);
        telemetry.addData("  Max Velocity", "%.1f in/s", MAX_BALL_VELOCITY);
        telemetry.addData("  Min Velocity", "%.1f in/s", MIN_BALL_VELOCITY);
        telemetry.addData("  Launcher Height", "%.1f in", LAUNCHER_HEIGHT_ABOVE_GROUND);

        // Horizontal alignment status (PD Controller)
        telemetry.addData("─── Horizontal Align (PD) ───", "");
        telemetry.addData("  Controller", "P=%.3f, D=%.3f, Deadband=±%.1f°", ALIGN_KP, ALIGN_KD, ALIGN_DEADBAND);
        telemetry.addData("  Auto-Align", autoAlignEnabled ? "ACTIVE" : "INACTIVE");
        if (desiredTag != null) {
            double bearingError = desiredTag.ftcPose.bearing;
            double yawOffset = desiredTag.ftcPose.yaw;
            double lateralOffset = desiredTag.ftcPose.x;
            boolean bearingAligned = Math.abs(bearingError) < ALIGN_TOLERANCE;
            boolean inDeadband = Math.abs(bearingError) <= ALIGN_DEADBAND;

            telemetry.addData("  Bearing (Turn)", "%.2f° %s", bearingError, bearingAligned ? "✓" : "↻");
            telemetry.addData("  Yaw (Tag Rot)", "%.2f°", yawOffset);
            telemetry.addData("  Lateral Offset", "%.2f inches %s", lateralOffset,
                    Math.abs(lateralOffset) < 2.0 ? "✓" : "○");

            if (inDeadband) {
                telemetry.addData("  Status", "✓ In Deadband (stable)");
            } else if (bearingAligned) {
                telemetry.addData("  Status", "✓ ALIGNED");
            } else {
                telemetry.addData("  Status", "✗ CORRECTING");
            }

            if (autoAlignEnabled && !inDeadband) {
                // Calculate what the PD controller would output (for debug)
                double deltaTime = lastAlignmentTime > 0 ? (System.nanoTime() - lastAlignmentTime) / 1e9 : 0;
                double derivative = (deltaTime > 0.001 && deltaTime < 0.5)
                        ? (bearingError - lastBearingError) / deltaTime
                        : 0;
                double pTerm = ALIGN_KP * bearingError;
                double dTerm = ALIGN_KD * derivative;
                double turnCorrection = pTerm + dTerm;

                // Apply minimum threshold
                if (Math.abs(turnCorrection) > 0 && Math.abs(turnCorrection) < ALIGN_MIN_TURN_POWER) {
                    turnCorrection = Math.copySign(ALIGN_MIN_TURN_POWER, turnCorrection);
                }
                turnCorrection = Range.clip(turnCorrection, -ALIGN_MAX_TURN_POWER, ALIGN_MAX_TURN_POWER);

                telemetry.addData("  P Term", "%.3f", pTerm);
                telemetry.addData("  D Term", "%.3f (rate: %.1f°/s)", dTerm, derivative);
                telemetry.addData("  Turn Power", "%.3f", turnCorrection);
            }
        } else {
            telemetry.addData("  Status", "No AprilTag detected");
        }

        telemetry.addLine();

        // Auto-aim status
        telemetry.addData("═══ SHOOTING MODE ═══", "");
        telemetry.addData("Mode", autoAimEnabled ? "🤖 AUTO-AIM ENABLED" : "👤 MANUAL CONTROL");
        telemetry.addData("Toggle Mode", "Press A button");

        if (autoAimEnabled) {
            // Auto-aim mode information
            telemetry.addLine();
            telemetry.addData("─── Auto-Aim Status ───", "");
            if (desiredTag != null) {
                telemetry.addData("Target Lock", "✓ LOCKED - Tag #%d", desiredTag.id);
                telemetry.addData("Distance", "%.1f inches", targetDistance);
                telemetry.addData("Elevation", "%.1f inches %s", targetElevation,
                        targetElevation > 0 ? "↑" : "↓");
                telemetry.addData("Launch Angle", "%.1f°", calculatedAngle);
                telemetry.addData("Launch Power", "%.0f%%", calculatedPower * 100);
                telemetry.addData("Ball Velocity", "%.1f in/s", requiredVelocity);
                telemetry.addData("Ready to Fire", canHitTarget ? "✓ YES - Press RB" : "✗ OUT OF RANGE");
            } else {
                telemetry.addData("Target Lock", "✗ Searching for AprilTag...");
                telemetry.addData("Status", "Point camera at target");
            }
        } else {
            // Manual mode information
            telemetry.addLine();
            telemetry.addData("─── Manual Settings ───", "");
            telemetry.addData("Launch Angle", "%.1f° (D-Pad ↑↓ to adjust)", targetLaunchAngle);
            double rampRelative = targetLaunchAngle - LAUNCHER_RAMP_ANGLE_DEGREES;
            telemetry.addData("Ramp Relative", "%.1f° from 30° ramp", rampRelative);
            telemetry.addData("Launch Power", "%.0f%% (D-Pad ←→ to adjust)", currentLauncherPower * 100);
            telemetry.addData("Servo Position", "%.3f", currentLauncherServoPosition);
            telemetry.addData("Ready to Fire", "✓ YES - Press RB");
        }

        telemetry.addLine();

        // AprilTag information
        telemetry.addData("═══ APRILTAG DETECTION ═══", "");
        if (visionPortal != null && aprilTag != null) {
            if (desiredTag != null) {
                telemetry.addData("🎯 AprilTag", "ID %d - %s", desiredTag.id,
                        desiredTag.metadata != null ? desiredTag.metadata.name : "Unknown");
                telemetry.addData("  X", "%.1f", desiredTag.ftcPose.x);
                telemetry.addData("  Y", "%.1f", desiredTag.ftcPose.y);
                telemetry.addData("  Z", "%.1f", desiredTag.ftcPose.z);
                telemetry.addData("  Roll", "%.1f°", desiredTag.ftcPose.range);
                telemetry.addData("  Pitch", "%.1f°", desiredTag.ftcPose.bearing);
                telemetry.addData("  Yaw", "%.1f°", desiredTag.ftcPose.yaw);
                telemetry.addData("  Range", "%.1f inches", desiredTag.ftcPose.range);
                telemetry.addData("  Bearing", "%.1f°", desiredTag.ftcPose.bearing);
                telemetry.addData("  Elevation", "%.1f°", desiredTag.ftcPose.elevation);
            } else {
                telemetry.addData("🎯 AprilTag", "No targets detected");
            }
        } else {
            telemetry.addData("🎯 AprilTag", "N/A - Camera not found");
        }

        telemetry.addLine();

        // Device status
        telemetry.addData("═══ DEVICE STATUS ═══", "");
        telemetry.addData("Drive Motors", (frontLeftDrive != null && frontRightDrive != null &&
                backLeftDrive != null && backRightDrive != null) ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("Intake Servo", intakeServo != null ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("Launchers",
                (leftLauncherMotor != null && rightLauncherMotor != null) ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("Ball Pusher", ballPusherServo != null ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("Conveyor Servo", conveyorServo != null ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("RGB Light", rgbLight != null ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("Angle Servo", angleServo != null ? "✓ Enabled" : "✗ Disabled");
        telemetry.addData("AprilTag Vision", (visionPortal != null && aprilTag != null) ? "✓ Enabled" : "✗ Disabled");

        telemetry.addLine();

        // Controls reminder
        telemetry.addData("═══ CONTROLS ═══", "");
        telemetry.addData("Sticks", "L: Drive | R-X: Turn");
        telemetry.addData("Triggers", "RT: Conveyor Forward | LT: Conveyor Reverse");
        telemetry.addData("Buttons", "A: Toggle Auto/Manual | B: Toggle Intake+Conveyor | Y: E-Stop");
        telemetry.addData("Fire", "RB: Continuous Fire");

        if (autoAimEnabled) {
            telemetry.addData("Auto-Aim Mode", "Auto ballistics with manual align");
            telemetry.addData("  Usage", "Point at AprilTag, HOLD LB to align");
            telemetry.addData("  Note", "D-Pad disabled | System auto-calculates");
        } else {
            telemetry.addData("Manual Mode", "LB: Manual Align | D-Pad: Adjust");
            telemetry.addData("  Adjust", "↑↓: Angle | ←→: Power");
            telemetry.addData("  Align", "HOLD LB to turn & face AprilTag");
        }

        telemetry.update();
    }

    /**
     * Display startup information
     */
    private void displayStartupInfo() {
        telemetry.clear();
        telemetry.addData("🎮", "Simple TeleOp - Auto-Aim + Manual");
        telemetry.addData("Status", "Ready to Start!");
        telemetry.addLine();
        telemetry.addData("✓ Systems", "All Initialized");
        telemetry.addLine();
        telemetry.addData("Default Mode", "Auto-Aim ENABLED");
        telemetry.addData("Toggle Mode", "Press A button");
        telemetry.addData("Trajectory", "High-Arc Ballistics (15° boost)");
        telemetry.addLine();
        telemetry.addData("⚠️ Important", "Y = Emergency Stop");
        telemetry.addLine();
        telemetry.addData("Intake/Conveyor", "B: Toggle ON/OFF | RT: Forward | LT: Reverse");
        telemetry.addData("Auto Mode", "AUTO-AIM | Point at AprilTag");
        telemetry.addData("  System", "LB: Align | Auto calculates angle/power | RB: Fire");
        telemetry.addData("Manual Mode", "LB: Align | D-Pad: Adjust angle/power | RB: Fire");
        telemetry.addData("Ball Pusher", "Automatically cycles while RB held");
        telemetry.update();
    }

    /**
     * Set manual camera exposure and focus for better AprilTag detection
     */
    private void setManualExposure(int exposureMS, int gain) {
        if (visionPortal == null)
            return;

        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            while (!isStopRequested() && (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING)) {
                sleep(20);
            }
        }

        if (!isStopRequested()) {
            try {
                // Set manual exposure
                ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
                if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                    exposureControl.setMode(ExposureControl.Mode.Manual);
                    sleep(50);
                }
                exposureControl.setExposure((long) exposureMS, TimeUnit.MILLISECONDS);
                sleep(20);

                // Set gain
                GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
                gainControl.setGain(gain);
                sleep(20);

                // Set manual focus to prevent auto-focus issues
                FocusControl focusControl = visionPortal.getCameraControl(FocusControl.class);
                if (focusControl != null) {
                    if (focusControl.getMode() != FocusControl.Mode.Fixed) {
                        focusControl.setMode(FocusControl.Mode.Fixed);
                        sleep(50);
                    }
                    // Set focus length - 0 is infinity, higher values are closer
                    // For AprilTag detection at medium distance, use a value around 50-100
                    focusControl.setFocusLength(50); // Adjust this value based on your typical detection distance
                    sleep(20);
                    telemetry.addData("Camera Focus", "Fixed at distance 50");
                }
            } catch (Exception e) {
                telemetry.addData("Camera Setup", "Unable to set manual controls: " + e.getMessage());
            }
        }
    }

    /**
     * Cleanup resources when opmode ends
     */
    private void cleanup() {
        // Stop all motors and servos
        if (frontLeftDrive != null)
            frontLeftDrive.setPower(0);
        if (frontRightDrive != null)
            frontRightDrive.setPower(0);
        if (backLeftDrive != null)
            backLeftDrive.setPower(0);
        if (backRightDrive != null)
            backRightDrive.setPower(0);
        if (intakeServo != null)
            intakeServo.setPower(0);
        if (leftLauncherMotor != null)
            leftLauncherMotor.setPower(0);
        if (rightLauncherMotor != null)
            rightLauncherMotor.setPower(0);
        if (conveyorServo != null)
            conveyorServo.setPower(0);

        // Turn off RGB light
        if (rgbLight != null) {
            rgbLight.setPosition(LIGHT_OFF);
        }

        // Reset angle servo to middle position
        if (angleServo != null) {
            angleServo.setPosition(0.5);
        }

        // Reset ball pusher to rest position
        if (ballPusherServo != null) {
            ballPusherServo.setPosition(PUSHER_REST_POSITION);
        }

        // Stop camera streaming
        if (dashboard != null) {
            dashboard.stopCameraStream();
        }

        telemetry.addData("Status", "Shutdown complete");
        telemetry.update();
    }
}
