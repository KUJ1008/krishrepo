package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * OuttakeSubsystem - Manages ball launching mechanism
 *
 * Responsibilities:
 * - Control launcher motors (velocity control)
 * - Control angle servo (launch angle adjustment)
 * - Control ball pusher servo (feeding balls into launcher)
 * - Manage firing state machine for continuous shooting
 */
@Config
public class OuttakeSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    // Hardware names
    public static final String LEFT_LAUNCHER_NAME = "leftLauncher";
    public static final String RIGHT_LAUNCHER_NAME = "rightLauncher";
    public static final String ANGLE_SERVO_NAME = "angleServo";
    public static final String BALL_PUSHER_NAME = "ballPusherServo";

    // ==================== FTC DASHBOARD CONFIGURABLE PARAMETERS ====================

    public static class Params {
        // Motor specifications - GoBILDA 6000 RPM Motors
        public double MOTOR_TICKS_PER_REV = 28.0;
        public double MOTOR_MAX_RPM = 6000.0;
        public double MAX_LAUNCHER_POWER = 1.0;
        public double MIN_LAUNCHER_POWER = 0.1;
        public double VELOCITY_CALIBRATION_FACTOR_CLOSE = 1.7; // % boost
        public double VELOCITY_CALIBRATION_FACTOR_FAR = 1.8; // % boost
        public double TARGET_RPM_PERCENTAGE = 0.95; // % of target RPM to consider "ready"
        public long SPINUP_TIMEOUT_MS = 1000; // Maximum time to wait for motors to reach speed

        // Launcher motor velocity PIDF (tuned for GoBILDA 6000 RPM motors on REV
        // Control Hub)
        //
        // For the goBILDA 6000 RPM flywheel motors, the REV Control Hub uses a PIDF
        // loop (run on-motor-controller) to hold whatever velocity you command:
        //
        //  - P / Proportional (Kp): compares target vs. measured RPM. Too low → sluggish
        // correction; too high → oscillation or buzzing.
        //
        //  - I / Integral (Ki): accumulates any long-term error (useful if friction or
        // battery sag keeps it below target). Start tiny; big values will wind up and
        // slow recovery.
        //
        //  - D / Derivative (Kd): reacts to the rate of change; usually left at zero for
        // shooters—our velocity sensor is quantized, so D often injects noise.
        //
        //  - F / Feed-forward (Kf): baseline voltage needed to spin at a given speed.
        //
        // Think of it as the open-loop “throttle” from 0→6000 RPM. If Kf is too small,
        // the wheel can’t reach target even with PID; too big and it overshoots before
        // PID reins it in.
        //
        // The controller first applies Kf × targetVel to get close, then trims with PID
        // so the actual speed matches. When you load the wheel (ball contact), P and I
        // spike motor output to maintain the setpoint. When the ball leaves, those
        // terms drop so it doesn’t overshoot.
        //
        // Practical tuning sequence for these motors:
        //
        //  - Set Kf so the wheel, unloaded, lands near your desired RPM.
        //  - Raise Kp until it corrects quickly but doesn’t oscillate.
        //  - Add a little Ki only if there’s still a steady bias under load.
        //  - Leave Kd at 0 unless you see ringing you can’t solve with Kp.
        //
        // Log actual vs. target RPM while firing to validate; adjust the constants
        // until the spike/settle behavior is acceptable.
        public boolean USE_VELOCITY_PID = true;
        public double LEFT_VELOCITY_KP = 0.2;
        public double LEFT_VELOCITY_KI = 0.001;
        public double LEFT_VELOCITY_KD = 0.0;
        public double LEFT_VELOCITY_KF = 12;
        public double RIGHT_VELOCITY_KP = 0.2;
        public double RIGHT_VELOCITY_KI = 0.001;
        public double RIGHT_VELOCITY_KD = 0.0;
        public double RIGHT_VELOCITY_KF = 13;

        // Wheel specifications - GoBILDA Rhino Wheel
        public double WHEEL_DIAMETER_MM = 72.0; // 72mm diameter
        public double WHEEL_DIAMETER_INCHES = WHEEL_DIAMETER_MM / 25.4; // Convert to inches (2.83")
        public double WHEEL_CIRCUMFERENCE_INCHES = Math.PI * WHEEL_DIAMETER_INCHES; // ~8.90 inches

        // Angle servo configuration
        public double SERVO_MIN_ANGLE_POSITION = 1.0; // Servo position at minimum angle
        public double SERVO_MAX_ANGLE_POSITION = 0.0; // Servo position at maximum angle

        // Launcher mounting
        public double MIN_LAUNCH_ANGLE_DEGREES = 44.0;
        public double MAX_LAUNCH_ANGLE_DEGREES = 82.0;
        public double LAUNCHER_RAMP_ANGLE_DEGREES = 34.0; // Launcher mounted on 30° ramp
        public double LAUNCHER_FORWARD_OFFSET = 0.0; // inches from camera
        public double TARGET_HORIZONTAL_OFFSET = 0.0; // inches left/right

        // Ball pusher configuration - GoBILDA 2000 Series Dual Mode Servo (25-2,
        // Torque)
        // Specs: 40 RPM @ 4.8V, 50 RPM @ 6.0V, 60 RPM @ 7.4V
        // Operating range: 300° (not standard 180°)
        // Calculation: 40 RPM = 1500ms per 360° rotation
        // Travel range: 0.6 (60% of servo range) = 180° (0.6 × 300°)
        // Base time: (180/360) × 1500ms = 750ms
        // Safety margin: 1.3x for settling time and load variations
        public double PUSHER_SERVO_RPM = 40.0; // At 4.8V (use 50 for 6.0V, 60 for 7.4V)
        public double PUSHER_SERVO_RANGE_DEGREES = 300.0; // GoBilda dual mode servo spec
        public double PUSHER_REST_POSITION = 0.8;
        public double PUSHER_PUSH_POSITION = 0.2;
        public double PUSHER_SAFETY_MARGIN = 0.8; // Safety margin for pusher timeout calculation
        public long PUSHER_REST_EXTRA_TIME_MS = 0; // Additional dwell time at rest to let conveyor feed

        // Voltage compensation - compensates for battery voltage variations
        // Robot shoots correctly at 12.5V-12.7V, so we use 12.6V as reference
        public double REFERENCE_VOLTAGE = 12.6; // Voltage at which shooting is calibrated
        public boolean ENABLE_VOLTAGE_COMPENSATION = true; // Enable/disable voltage compensation
    }

    public static Params PARAMS = new Params();

    // ==================== HARDWARE COMPONENTS ====================

    private DcMotorEx leftLauncherMotor = null;
    private DcMotorEx rightLauncherMotor = null;
    private Servo angleServo = null;
    private Servo ballPusherServo = null;
    private VoltageSensor voltageSensor = null;
    private VisionSubsystem visionSubsystem = null;
    private boolean isInitialized = false;

    // ==================== STATE VARIABLES ====================

    // Firing state machine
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

    private double currentAngle = 45.0; // Degrees - will be set to params.minLaunchAngleDegrees on init
    private double currentServoPosition = 1.0; // Will be set to params.servoMinPosition on init
    private double targetRPM = 0.0;
    private double targetBallVelocity = 0.0;
    private double velocityCalibrationFactor = PARAMS.VELOCITY_CALIBRATION_FACTOR_CLOSE;

    // ==================== CONSTRUCTOR ====================

    /**
     * Create an OuttakeSubsystem with default parameters
     */
    public OuttakeSubsystem() {
        // Use default values
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the outtake subsystem
     *
     * @param hardwareMap The robot's hardware map
     * @return true if initialization successful
     */
    public boolean init(HardwareMap hardwareMap) {
        boolean success = true;

        // Initialize launcher motors
        try {
            leftLauncherMotor = hardwareMap.get(DcMotorEx.class, LEFT_LAUNCHER_NAME);
            rightLauncherMotor = hardwareMap.get(DcMotorEx.class, RIGHT_LAUNCHER_NAME);

            leftLauncherMotor.setDirection(DcMotor.Direction.FORWARD);
            rightLauncherMotor.setDirection(DcMotor.Direction.REVERSE);

            leftLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            leftLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightLauncherMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            leftLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightLauncherMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            if (PARAMS.USE_VELOCITY_PID) {
                // Apply tuned velocity PIDF coefficients
                leftLauncherMotor.setVelocityPIDFCoefficients(
                        PARAMS.LEFT_VELOCITY_KP,
                        PARAMS.LEFT_VELOCITY_KI,
                        PARAMS.LEFT_VELOCITY_KD,
                        PARAMS.LEFT_VELOCITY_KF);
                rightLauncherMotor.setVelocityPIDFCoefficients(
                        PARAMS.RIGHT_VELOCITY_KP,
                        PARAMS.RIGHT_VELOCITY_KI,
                        PARAMS.RIGHT_VELOCITY_KD,
                        PARAMS.RIGHT_VELOCITY_KF);
            }

            leftLauncherMotor.setPower(0.0);
            rightLauncherMotor.setPower(0.0);

        } catch (Exception e) {
            success = false;
        }

        // Initialize angle servo
        try {
            angleServo = hardwareMap.get(Servo.class, ANGLE_SERVO_NAME);
            angleServo.setPosition(PARAMS.SERVO_MIN_ANGLE_POSITION);
            currentServoPosition = PARAMS.SERVO_MIN_ANGLE_POSITION;
            currentAngle = PARAMS.MIN_LAUNCH_ANGLE_DEGREES; // Set initial angle to minimum

        } catch (Exception e) {
            success = false;
        }

        // Initialize ball pusher servo
        try {
            ballPusherServo = hardwareMap.get(Servo.class, BALL_PUSHER_NAME);
            ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);

        } catch (Exception e) {
            success = false;
        }

        // Initialize voltage sensor for voltage compensation
        // Note: Voltage sensor is optional - subsystem will work without it, just without compensation
        try {
            voltageSensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            // Voltage sensor not critical - subsystem will work without compensation
            // Don't set success = false here, as the subsystem can still function
        }

        isInitialized = success && (leftLauncherMotor != null) && (rightLauncherMotor != null);
        return isInitialized;
    }

    // ==================== CONTROL METHODS ====================

    /**
     * Set launch angle in degrees (absolute angle from horizontal)
     * Automatically converts to ramp-relative servo position
     *
     * @param angleDegrees Launch angle in degrees
     */
    public void setAngle(double angleDegrees) {
        if (angleServo == null)
            return;

        // Clamp angle to valid range
        currentAngle = Range.clip(angleDegrees, PARAMS.MIN_LAUNCH_ANGLE_DEGREES, PARAMS.MAX_LAUNCH_ANGLE_DEGREES);

        // Convert absolute launch angle to ramp-relative angle for servo
        double rampRelativeAngle = currentAngle - PARAMS.LAUNCHER_RAMP_ANGLE_DEGREES;
        double minRelativeAngle = PARAMS.MIN_LAUNCH_ANGLE_DEGREES - PARAMS.LAUNCHER_RAMP_ANGLE_DEGREES;
        double maxRelativeAngle = PARAMS.MAX_LAUNCH_ANGLE_DEGREES - PARAMS.LAUNCHER_RAMP_ANGLE_DEGREES;

        // Calculate angle ratio (0.0 at min angle, 1.0 at max angle)
        double angleRatio = (rampRelativeAngle - minRelativeAngle) / (maxRelativeAngle - minRelativeAngle);

        // Map to inverted servo range: MIN=1.0 (low angle) → MAX=0.0 (high angle)
        currentServoPosition = PARAMS.SERVO_MIN_ANGLE_POSITION - angleRatio * (PARAMS.SERVO_MIN_ANGLE_POSITION - PARAMS.SERVO_MAX_ANGLE_POSITION);
        currentServoPosition = Range.clip(currentServoPosition, PARAMS.SERVO_MAX_ANGLE_POSITION, PARAMS.SERVO_MIN_ANGLE_POSITION);

        angleServo.setPosition(currentServoPosition);
    }


    /**
     * Set launcher velocity directly from required ball velocity
     * Applies voltage compensation to maintain consistent launch velocity across battery voltages
     * Automatically updates calibration factor based on vision subsystem cameraY
     *
     * @param requiredBallVelocity Required ball velocity in inches per second
     */
    public void setVelocity(double requiredBallVelocity) {
        if (leftLauncherMotor == null || rightLauncherMotor == null)
            return;

        if (requiredBallVelocity <= 0.0) {
            stopLauncherMotors();
            targetRPM = 0.0;
            targetBallVelocity = 0.0;
            return;
        }

        // Update calibration factor based on vision subsystem cameraY
        updateCalibrationFactorFromVision();

        // Apply voltage compensation if enabled
        double compensatedBallVelocity = requiredBallVelocity;
        if (PARAMS.ENABLE_VOLTAGE_COMPENSATION && voltageSensor != null) {
            double currentVoltage = voltageSensor.getVoltage();
            if (currentVoltage > 0) {
                // Compensate: higher voltage = reduce target velocity proportionally
                // Formula: compensated = target * (reference / actual)
                // At 13V with 12.6V reference: compensated = target * (12.6/13.0) = target * 0.969
                compensatedBallVelocity = requiredBallVelocity * (PARAMS.REFERENCE_VOLTAGE / currentVoltage);
            }
        }

        // Convert required ball velocity to motor RPM and clamp to achievable range
        double requiredRPM = Math.abs(ballVelocityToRpm(compensatedBallVelocity));
        double maxRPM = PARAMS.MOTOR_MAX_RPM * PARAMS.MAX_LAUNCHER_POWER;
        double minRPM = PARAMS.MOTOR_MAX_RPM * PARAMS.MIN_LAUNCHER_POWER;
        targetRPM = Range.clip(requiredRPM, 0.0, maxRPM);
        if (!PARAMS.USE_VELOCITY_PID && targetRPM > 0.0) {
            targetRPM = Math.max(targetRPM, minRPM);
        }
        targetBallVelocity = rpmToBallVelocity(targetRPM);

        double targetVelocity = (targetRPM * PARAMS.MOTOR_TICKS_PER_REV) / 60.0;
        leftLauncherMotor.setVelocity(targetVelocity);
        rightLauncherMotor.setVelocity(targetVelocity);
    }

    private void stopLauncherMotors() {
        if (leftLauncherMotor == null || rightLauncherMotor == null) {
            return;
        }

        leftLauncherMotor.setVelocity(0.0);
        rightLauncherMotor.setVelocity(0.0);
        targetRPM = 0.0;
        targetBallVelocity = 0.0;
    }

    /**
     * Stop the launcher motors
     */
    public void stop() {
        stopLauncherMotors();
        pusherState = PusherState.IDLE;
        if (ballPusherServo != null) {
            ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);
        }
    }

    /**
     * Update the firing state machine
     * Call this in the main loop when firing is active
     *
     * @param shouldFire  true to continue firing, false to stop
     * @param targetVelocity The desired ball velocity in inches per second
     */
    public void updateFiring(boolean shouldFire, double targetVelocity) {
        if (leftLauncherMotor == null || rightLauncherMotor == null || ballPusherServo == null) {
            return;
        }

        // If button released, go back to idle
        if (!shouldFire && pusherState != PusherState.IDLE) {
            pusherState = PusherState.IDLE;
            stopLauncherMotors();
            ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);
            return;
        }

        // State machine for continuous ball pusher cycling
        switch (pusherState) {
            case IDLE:
                // Check for button press to start sequence
                if (shouldFire && targetVelocity > 0) {
                    // Start spinning up the launcher
                    pusherState = PusherState.SPINNING_UP;
                    spinupStartTime = System.currentTimeMillis();
                    setVelocity(targetVelocity);
                } else {
                    // Keep motors off when idle
                    stopLauncherMotors();
                    ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);
                }
                break;

            case SPINNING_UP:
                // Keep motors spinning at target velocity
                setVelocity(targetVelocity);
                ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);

                // Check if motors are at speed OR timeout reached
                long spinupTime = System.currentTimeMillis() - spinupStartTime;
                boolean atSpeed = isAtVelocity(targetVelocity);
                boolean timedOut = spinupTime >= PARAMS.SPINUP_TIMEOUT_MS;

                if (atSpeed || timedOut) {
                    // Motors are at speed (or timeout), engage pusher
                    pusherState = PusherState.PUSHING;
                    ballPusherServo.setPosition(PARAMS.PUSHER_PUSH_POSITION);
                }
                break;

            case PUSHING:
                // Move servo to push position
                setVelocity(targetVelocity);
                ballPusherServo.setPosition(PARAMS.PUSHER_PUSH_POSITION);

                // Transition to waiting state
                pusherState = PusherState.WAITING_AT_PUSH;
                positionWaitStartTime = System.currentTimeMillis();
                break;

            case WAITING_AT_PUSH:
                // Keep motors running while waiting for servo to physically reach push position
                setVelocity(targetVelocity);
                ballPusherServo.setPosition(PARAMS.PUSHER_PUSH_POSITION);

                // Check if enough time has elapsed for servo to reach position
                long pushWaitTime = System.currentTimeMillis() - positionWaitStartTime;
                if (pushWaitTime >= calculatePusherTimeout()) {
                    // Servo should have physically reached push position, now return to rest
                    pusherState = PusherState.RETURNING;
                }
                break;

            case RETURNING:
                // Move servo to rest position
                setVelocity(targetVelocity);
                ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);

                // Transition to waiting state
                pusherState = PusherState.WAITING_AT_REST;
                positionWaitStartTime = System.currentTimeMillis();
                break;

            case WAITING_AT_REST:
                // Keep motors running while waiting for servo to physically return
                setVelocity(targetVelocity);
                ballPusherServo.setPosition(PARAMS.PUSHER_REST_POSITION);

                // Check if enough time has elapsed for servo to reach rest position
                long restWaitTime = System.currentTimeMillis() - positionWaitStartTime;
                if (restWaitTime >= calculateRestWaitTimeout()) {
                    // Servo should have physically reached rest position
                    // If button still held, cycle back to pushing (check speed first)
                    if (shouldFire && targetVelocity > 0) {
                        // Check if still at speed, if so push again
                        if (isAtVelocity(targetVelocity)) {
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
    }

    /**
     * Check if launcher motors are at target velocity
     *
     * @param targetVelocity The target ball velocity in inches per second
     * @return true if both motors are at or above target percentage of velocity
     */
    public boolean isAtVelocity(double targetVelocity) {
        if (leftLauncherMotor == null || rightLauncherMotor == null) {
            return false;
        }

        // If target velocity is too low, consider it "at speed"
        if (targetVelocity < 10.0) {
            return true;
        }

        // Calculate target RPM from velocity
        double targetRPM = ballVelocityToRpm(targetVelocity);
        double thresholdRPM = targetRPM * PARAMS.TARGET_RPM_PERCENTAGE;

        // Get current RPM for both motors
        double leftVelocity = leftLauncherMotor.getVelocity(); // ticks per second
        double rightVelocity = rightLauncherMotor.getVelocity();
        double leftRPM = Math.abs((leftVelocity / PARAMS.MOTOR_TICKS_PER_REV) * 60.0);
        double rightRPM = Math.abs((rightVelocity / PARAMS.MOTOR_TICKS_PER_REV) * 60.0);

        // Check if both motors are at speed
        return (leftRPM >= thresholdRPM && rightRPM >= thresholdRPM);
    }

    // ==================== QUERY METHODS ====================

    /**
     * Get current launch angle
     */
    public double getAngle() {
        return currentAngle;
    }

    /**
     * Get current servo position
     */
    public double getServoPosition() {
        return currentServoPosition;
    }

    /**
     * Get current pusher state
     */
    public String getPusherState() {
        return pusherState.toString();
    }

    /**
     * Check if currently firing
     */
    public boolean isFiring() {
        return pusherState != PusherState.IDLE;
    }

    /**
     * Get left motor RPM
     */
    public double getLeftRPM() {
        if (leftLauncherMotor == null)
            return 0.0;
        double velocity = leftLauncherMotor.getVelocity();
        return Math.abs((velocity / PARAMS.MOTOR_TICKS_PER_REV) * 60.0);
    }

    /**
     * Get right motor RPM
     */
    public double getRightRPM() {
        if (rightLauncherMotor == null)
            return 0.0;
        double velocity = rightLauncherMotor.getVelocity();
        return Math.abs((velocity / PARAMS.MOTOR_TICKS_PER_REV) * 60.0);
    }


    /**
     * Get current target RPM for launcher motors
     */
    public double getTargetRPM() {
        return targetRPM;
    }

    /**
     * Get current target ball velocity based on commanded RPM
     *
     * @return Target ball velocity in inches per second
     */
    public double getTargetBallVelocity() {
        return targetBallVelocity;
    }


    /**
     * Get ball pusher servo position
     */
    public double getBallPusherPosition() {
        return ballPusherServo != null ? ballPusherServo.getPosition() : 0.0;
    }

    /**
     * Get time elapsed in current state (for SPINNING_UP and WAITING states)
     */
    public long getStateElapsedTime() {
        switch (pusherState) {
            case SPINNING_UP:
                return System.currentTimeMillis() - spinupStartTime;
            case WAITING_AT_PUSH:
            case WAITING_AT_REST:
                return System.currentTimeMillis() - positionWaitStartTime;
            default:
                return 0;
        }
    }

    /**
     * Check if outtake is initialized
     */
    public boolean isInitialized() {
        return isInitialized;
    }

    // ==================== VELOCITY CALCULATION METHODS ====================

    /**
     * Calculate ball velocity (inches/s) from motor RPM
     * Uses Gobilda Rhino wheel specifications (72mm diameter)
     *
     * @param rpm Motor RPM
     * @return Ball velocity in inches per second
     */
    public double rpmToBallVelocity(double rpm) {
        // Linear velocity = RPM * circumference / 60 (convert per minute to per second)
        double ballVelocity = (rpm * PARAMS.WHEEL_CIRCUMFERENCE_INCHES) / 60.0;
        return ballVelocity / velocityCalibrationFactor; // Apply calibration - higher factor means lower effective velocity
    }

    /**
     * Calculate required motor RPM from desired ball velocity
     *
     * @param velocityInchesPerSecond Desired ball velocity in inches per second
     * @return Required motor RPM
     */
    public double ballVelocityToRpm(double velocityInchesPerSecond) {
        // RPM = (velocity * 60) / circumference
        // Apply calibration factor - higher factor means more RPM needed for same velocity
        return (velocityInchesPerSecond * 60.0 * velocityCalibrationFactor) / PARAMS.WHEEL_CIRCUMFERENCE_INCHES;
    }

    /**
     * Get current ball velocity based on left motor RPM
     *
     * @return Current ball velocity in inches per second
     */
    public double getCurrentBallVelocity() {
        return rpmToBallVelocity(getLeftRPM());
    }

    /**
     * Get average ball velocity from both motors
     *
     * @return Average ball velocity in inches per second
     */
    public double getAverageBallVelocity() {
        double avgRpm = (getLeftRPM() + getRightRPM()) / 2.0;
        return rpmToBallVelocity(avgRpm);
    }

    /**
     * Get maximum ball velocity at full motor power
     *
     * @return Maximum ball velocity in inches per second
     */
    public double getMaxBallVelocity() {
        return rpmToBallVelocity(PARAMS.MOTOR_MAX_RPM * PARAMS.MAX_LAUNCHER_POWER);
    }

    /**
     * Get minimum ball velocity at minimum launcher power
     *
     * @return Minimum ball velocity in inches per second
     */
    public double getMinBallVelocity() {
        return rpmToBallVelocity(PARAMS.MOTOR_MAX_RPM * PARAMS.MIN_LAUNCHER_POWER);
    }

    public double getMaxLauncherPower() {
        return PARAMS.MAX_LAUNCHER_POWER;
    }

    public double getMinLauncherPower() {
        return PARAMS.MIN_LAUNCHER_POWER;
    }

    /**
     * Get maximum ball velocity at full motor power (uncalibrated)
     *
     * @return Maximum ball velocity in inches per second (raw, no calibration factor)
     */
    public double getMaxBallVelocityUncalibrated() {
        double ballVelocity = (PARAMS.MOTOR_MAX_RPM * PARAMS.MAX_LAUNCHER_POWER * PARAMS.WHEEL_CIRCUMFERENCE_INCHES) / 60.0;
        return ballVelocity; // No calibration factor applied
    }

    /**
     * Get minimum ball velocity at minimum launcher power (uncalibrated)
     *
     * @return Minimum ball velocity in inches per second (raw, no calibration factor)
     */
    public double getMinBallVelocityUncalibrated() {
        double ballVelocity = (PARAMS.MOTOR_MAX_RPM * PARAMS.MIN_LAUNCHER_POWER * PARAMS.WHEEL_CIRCUMFERENCE_INCHES) / 60.0;
        return ballVelocity; // No calibration factor applied
    }

    /**
     * Get the velocity calibration factor
     *
     * @return The velocity calibration factor
     */
    public double getVelocityCalibrationFactor() {
        return velocityCalibrationFactor;
    }

    /**
     * Set the vision subsystem for automatic calibration factor updates
     *
     * @param visionSubsystem The vision subsystem instance
     */
    public void setVisionSubsystem(VisionSubsystem visionSubsystem) {
        this.visionSubsystem = visionSubsystem;
    }

    /**
     * Update velocity calibration factor based on vision subsystem camera Y position
     * Sets calibration factor to 1.8 if cameraY is greater than 50, otherwise uses default value
     * This method is called automatically from setVelocity() if vision subsystem is set
     */
    private void updateCalibrationFactorFromVision() {
        if (visionSubsystem != null && visionSubsystem.hasTarget()) {
            double cameraY = visionSubsystem.getTargetY();
            if (cameraY > 50) {
                velocityCalibrationFactor = PARAMS.VELOCITY_CALIBRATION_FACTOR_FAR;
            } else {
                // Reset to default value if cameraY is 50 or less
                velocityCalibrationFactor = PARAMS.VELOCITY_CALIBRATION_FACTOR_CLOSE;
            }
        }
    }

    /**
     * Get current ball velocity without calibration factor (raw velocity)
     *
     * @return Current ball velocity in inches per second (uncalibrated)
     */
    public double getCurrentBallVelocityUncalibrated() {
        double avgRpm = (getLeftRPM() + getRightRPM()) / 2.0;
        return (avgRpm * PARAMS.WHEEL_CIRCUMFERENCE_INCHES) / 60.0;
    }

    // Calculate pusher timeout based on servo specs
    private long calculatePusherTimeout() {
        double timePerRevMs = 60000.0 / PARAMS.PUSHER_SERVO_RPM; // Time for 360° in ms (1500ms @ 40 RPM)
        double travelRange = Math.abs(PARAMS.PUSHER_REST_POSITION - PARAMS.PUSHER_PUSH_POSITION); // 0.6
        double travelDegrees = travelRange * PARAMS.PUSHER_SERVO_RANGE_DEGREES; // 180° (0.6 × 300°)
        double baseTimeMs = (travelDegrees / 360.0) * timePerRevMs; // 750ms
        return (long) (baseTimeMs * PARAMS.PUSHER_SAFETY_MARGIN); // 975ms
    }

    private long calculateRestWaitTimeout() {
        return calculatePusherTimeout() + PARAMS.PUSHER_REST_EXTRA_TIME_MS;
    }

    public double getMinLaunchAngleDegrees() {
        return PARAMS.MIN_LAUNCH_ANGLE_DEGREES;
    }

    public double getMaxLaunchAngleDegrees() {
        return PARAMS.MAX_LAUNCH_ANGLE_DEGREES;
    }

    /**
     * Get current battery voltage
     *
     * @return Current battery voltage in volts, or 0.0 if voltage sensor not available
     */
    public double getBatteryVoltage() {
        if (voltageSensor != null) {
            return voltageSensor.getVoltage();
        }
        return 0.0;
    }

    /**
     * Check if voltage compensation is active
     *
     * @return true if voltage compensation is enabled and voltage sensor is available
     */
    public boolean isVoltageCompensationActive() {
        return PARAMS.ENABLE_VOLTAGE_COMPENSATION && voltageSensor != null;
    }

}
