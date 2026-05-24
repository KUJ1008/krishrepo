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
 * - Control ball gate servo (closed position blocks ball, open position feeds)
 * - Manage firing state machine for continuous shooting
 */
@Config
public class OuttakeSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    // Hardware names
    public static final String LEFT_LAUNCHER_NAME = "leftLauncher";
    public static final String RIGHT_LAUNCHER_NAME = "rightLauncher";
    public static final String ANGLE_SERVO_NAME = "angleServo";
    public static final String BALL_PUSHER_NAME = "pusherServo";

    // ==================== FTC DASHBOARD CONFIGURABLE PARAMETERS
    // ====================

    public static class Params {
        // Motor specifications - GoBILDA 6000 RPM Motors
        public double MOTOR_TICKS_PER_REV = 28.0;
        public double MOTOR_MAX_RPM = 6000.0;
        public double MAX_LAUNCHER_POWER = 1.0; // change this to change power
        public double MIN_LAUNCHER_POWER = 0.1;
        public double VELOCITY_CALIBRATION_FACTOR_CLOSE = 1.39; // lower to decrease power
        public double VELOCITY_CALIBRATION_FACTOR_FAR = 1.35; // lower to decrease power
        public double TARGET_RPM_PERCENTAGE = 1.0; // % of target RPM to consider "ready"
        public long  SPINUP_TIMEOUT_MS = 500; // Maximum time to wait for motors to reach speed
        // Launcher motor velocity PIDF (tuned for GoBILDA 600 RPM motors on REV
        // Control Hub)
        //
        // For the goBILDA 6000 RPM flywheel motors, the REV Control Hub uses a PIDF
        // loop (run on-motor-controller) to hold whatever velocity you command:
        //
        // - P / Proportional (Kp): compares target vs. measured RPM. Too low → sluggish
        // correction; too high → oscillation or buzzing.
        //
        // - I / Integral (Ki): accumulates any long-term error (useful if friction or
        // battery sag keeps it below target). Start tiny; big values will wind up and
        // slow recovery.
        //
        // - D / Derivative (Kd): reacts to the rate of change; usually left at zero for
        // shooters—our velocity sensor is quantized, so D often injects noise.
        //
        // - F / Feed-forward (Kf): baseline voltage needed to spin at a given speed.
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
        // - Set Kf so the wheel, unloaded, lands near your desired RPM.
        // - Raise Kp until it corrects quickly but doesn’t oscillate.
        // - Add a little Ki only if there’s still a steady bias under load.
        // - Leave Kd at 0 unless you see ringing you can’t solve with Kp.
        //
        // Log actual vs. target RPM while firing to validate; adjust the constants
        // until the spike/settle behavior is acceptable.
        public boolean USE_VELOCITY_PID = true;
        public double LEFT_VELOCITY_KP = 0.2; // 0.2
        public double LEFT_VELOCITY_KI = 0.001; // 0.001
        public double LEFT_VELOCITY_KD = 0.0; // 0.0
        public double LEFT_VELOCITY_KF = 14; // 14 lower is more to the right, higher is more to the left
        public double RIGHT_VELOCITY_KP = 0.2; // 0.2
        public double RIGHT_VELOCITY_KI = 0.001; //0.001
        public double RIGHT_VELOCITY_KD = 0.0; // 0.0
        public double RIGHT_VELOCITY_KF = 13; // 13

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
        public double LAUNCHER_FORWARD_OFFSET = -9.0; // change this to change offset(Height offset: 7, Vertical: 9,
                                                      // horizontal:0)
        public double TARGET_HORIZONTAL_OFFSET = 0.0; // change this to change offset

        // Ball gate servo configuration (closed = blocks ball, open = feeds into flywheel)
        public double PUSHER_GATE_CLOSED_POSITION = 0.22; // Servo position with gate closed (tune on robot)
        public double PUSHER_GATE_OPEN_POSITION = 0.4; // Servo position with gate open (tune on robot)
        public double PUSHER_POSITION_TOLERANCE = 0.02; // Servo units within target to consider "at position"
        public long PUSHER_MOVE_TIME_MS = 450; // Time for servo to reach commanded position

        // Ball gate timing configuration (test + tune these values)
        public long PUSHER_PUSH_TIME_MS = 5000; // Max time gate stays open per shot
        public long PUSHER_RETRACT_TIME_MS = 5000; // Max time to wait for gate to close
        public long PUSHER_COOLDOWN_MS = 2000; // Time to wait before next shot
        public long PUSHER_PRE_OPEN_WAIT_MS = 600; // Wait time after motors at speed before opening gate
        public long TRANSFER_REVERSE_MS = 2000; // Time to run transfer reverse before push (0 = disabled)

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
    private Servo pusherServo = null;
    private double pusherTargetPosition = 0.0;
    private long pusherMoveStartTime = 0;
    private VoltageSensor voltageSensor = null;
    private VisionSubsystem visionSubsystem = null;
    private boolean isInitialized = false;

    // ==================== STATE VARIABLES ====================

    // Firing state machine
    private enum PusherState {
        IDLE,
        SPINNING_UP,
        PUSHING,
        COOLDOWN
    }

    private PusherState pusherState = PusherState.IDLE;
    private long spinupStartTime = 0;
    private long spinupReadyTime = 0;
    private long pushingStartTime = 0;
    private long cooldownStartTime = 0;

    private double currentAngle = 67.0; // Degrees - will be set to params.minLaunchAngleDegrees on init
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

        // Initialize ball gate servo (closed at rest, open during push)
        try {
            pusherServo = hardwareMap.get(Servo.class, BALL_PUSHER_NAME);
            pusherTargetPosition = PARAMS.PUSHER_GATE_CLOSED_POSITION;
            pusherServo.setPosition(pusherTargetPosition);
            pusherMoveStartTime = System.currentTimeMillis() - PARAMS.PUSHER_MOVE_TIME_MS;

        } catch (Exception e) {
            success = false;
        }

        // Initialize voltage sensor for voltage compensation
        // Note: Voltage sensor is optional - subsystem will work without it, just
        // without compensation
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
        currentServoPosition = PARAMS.SERVO_MIN_ANGLE_POSITION
                - angleRatio * (PARAMS.SERVO_MIN_ANGLE_POSITION - PARAMS.SERVO_MAX_ANGLE_POSITION);
        currentServoPosition = Range.clip(currentServoPosition, PARAMS.SERVO_MAX_ANGLE_POSITION,
                PARAMS.SERVO_MIN_ANGLE_POSITION);

        angleServo.setPosition(currentServoPosition);
    }

    /**
     * Set launcher velocity directly from required ball velocity
     * Applies voltage compensation to maintain consistent launch velocity across
     * battery voltages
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
                // At 13V with 12.6V reference: compensated = target * (12.6/13.0) = target *
                // 0.969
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

    private void setPusherPosition(double position) {
        if (pusherServo == null) {
            return;
        }
        position = Range.clip(position, 0.0, 1.0);
        if (Math.abs(position - pusherTargetPosition) > PARAMS.PUSHER_POSITION_TOLERANCE) {
            pusherTargetPosition = position;
            pusherMoveStartTime = System.currentTimeMillis();
            pusherServo.setPosition(position);
        }
    }

    /** Close gate to block the ball. */
    private void closeGate() {
        setPusherPosition(PARAMS.PUSHER_GATE_CLOSED_POSITION);
    }

    /** Lift gate open so the ball can feed into the flywheel. */
    private void openGate() {
        setPusherPosition(PARAMS.PUSHER_GATE_OPEN_POSITION);
    }

    private boolean isGateClosed() {
        return Math.abs(pusherTargetPosition - PARAMS.PUSHER_GATE_CLOSED_POSITION) <= PARAMS.PUSHER_POSITION_TOLERANCE;
    }

    private boolean isGateOpen() {
        return Math.abs(pusherTargetPosition - PARAMS.PUSHER_GATE_OPEN_POSITION) <= PARAMS.PUSHER_POSITION_TOLERANCE;
    }

    private boolean isPusherAtTarget() {
        if (pusherServo == null) {
            return true;
        }
        return System.currentTimeMillis() - pusherMoveStartTime >= PARAMS.PUSHER_MOVE_TIME_MS;
    }

    /**
     * Stop the launcher motors
     */
    public void stop() {
        stopLauncherMotors();
        pusherState = PusherState.IDLE;
        closeGate();
    }

    /**
     * Update the firing state machine
     * Call this in the main loop when firing is active
     *
     * @param shouldFire     true to continue firing, false to stop
     * @param targetVelocity The desired ball velocity in inches per second
     * @param transfer       Transfer subsystem to reverse before push and run forward during push (may be null)
     */
    public void updateFiring(boolean shouldFire, double targetVelocity, TransferSubsystem transfer) {
        if (leftLauncherMotor == null || rightLauncherMotor == null || pusherServo == null) {
            return;
        }

        // If button released, go back to idle
        if (!shouldFire && pusherState != PusherState.IDLE) {
            pusherState = PusherState.IDLE;
            stopLauncherMotors();
            closeGate();
            if (transfer != null) {
                transfer.stop();
            }
            return;
        }

        // State machine for continuous ball gate cycling
        switch (pusherState) {
            case IDLE:
                // Check for button press to start sequence
                if (shouldFire && targetVelocity > 0) {
                    // Start spinning up motors
                    pusherState = PusherState.SPINNING_UP;
                    spinupStartTime = System.currentTimeMillis();
                    spinupReadyTime = 0;
                    closeGate();
                } else {
                    // Keep motors off when idle; gate closed to hold ball
                    stopLauncherMotors();
                    if (!isGateClosed() || !isPusherAtTarget()) {
                        closeGate();
                    }
                }
                break;

            case SPINNING_UP:
                // Keep motors spinning at target velocity; gate closed until ready
                setVelocity(targetVelocity);
                if (!isGateClosed() || !isPusherAtTarget()) {
                    closeGate();
                }

                long spinupTime = System.currentTimeMillis() - spinupStartTime;
                if (transfer != null) {
                    if (PARAMS.TRANSFER_REVERSE_MS > 0 && spinupTime < PARAMS.TRANSFER_REVERSE_MS) {
                        transfer.reverse();
                    } else {
                        transfer.stop();
                    }
                }

                // Check if motors are at speed OR timeout reached, then wait before opening gate
                boolean atSpeed = isAtVelocity(targetVelocity);
                boolean timedOut = spinupTime >= PARAMS.SPINUP_TIMEOUT_MS;

                if (atSpeed || timedOut) {
                    if (spinupReadyTime == 0) {
                        spinupReadyTime = System.currentTimeMillis();
                    }
                    if (System.currentTimeMillis() - spinupReadyTime >= PARAMS.PUSHER_PRE_OPEN_WAIT_MS) {
                        pusherState = PusherState.PUSHING;
                        pushingStartTime = System.currentTimeMillis();
                        spinupReadyTime = 0;
                        openGate();
                    }
                } else {
                    spinupReadyTime = 0;
                }
                break;

            case PUSHING:
                // Keep motors at target velocity; gate lifted to feed ball
                setVelocity(targetVelocity);
                if (!isGateOpen()) {
                    openGate();
                }
                if (transfer != null) {
                    transfer.forward();
                }

                long pushingTime = System.currentTimeMillis() - pushingStartTime;
                if (pushingTime >= PARAMS.PUSHER_PUSH_TIME_MS) {
                    // Open window complete, close gate and enter cooldown
                    pusherState = PusherState.COOLDOWN;
                    cooldownStartTime = System.currentTimeMillis();
                    closeGate();
                }
                break;

            case COOLDOWN:
                // Keep motors at target velocity during cooldown; gate closing
                setVelocity(targetVelocity);
                if (!isGateClosed() || !isPusherAtTarget()) {
                    closeGate();
                }

                long cooldownTime = System.currentTimeMillis() - cooldownStartTime;
                boolean gateClosed = (isGateClosed() && isPusherAtTarget())
                        || cooldownTime >= PARAMS.PUSHER_RETRACT_TIME_MS;
                if (gateClosed && cooldownTime >= PARAMS.PUSHER_COOLDOWN_MS) {
                    // Cooldown complete, spin up again for next ball
                    pusherState = PusherState.SPINNING_UP;
                    spinupStartTime = System.currentTimeMillis();
                    spinupReadyTime = 0;
                    closeGate();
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
     * Get ball gate servo commanded position (0.0–1.0)
     */
    public double getBallPusherPower() {
        return pusherTargetPosition;
    }

    /**
     * Get ball gate servo commanded position scaled to 0–1000 for telemetry
     */
    public int getPusherPosition() {
        return (int) (pusherTargetPosition * 1000.0);
    }

    /**
     * Get ball gate servo target position scaled to 0–1000 for telemetry
     */
    public int getPusherTargetPosition() {
        return (int) (pusherTargetPosition * 1000.0);
    }

    /**
     * Get time elapsed in current state (for SPINNING_UP state)
     */
    public long getStateElapsedTime() {
        switch (pusherState) {
            case SPINNING_UP:
                return System.currentTimeMillis() - spinupStartTime;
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
        return ballVelocity / velocityCalibrationFactor; // Apply calibration - higher factor means lower effective
                                                         // velocity
    }

    /**
     * Calculate required motor RPM from desired ball velocity
     *
     * @param velocityInchesPerSecond Desired ball velocity in inches per second
     * @return Required motor RPM
     */
    public double ballVelocityToRpm(double velocityInchesPerSecond) {
        // RPM = (velocity * 60) / circumference
        // Apply calibration factor - higher factor means more RPM needed for same
        // velocity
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
     * @return Maximum ball velocity in inches per second (raw, no calibration
     *         factor)
     */
    public double getMaxBallVelocityUncalibrated() {
        double ballVelocity = (PARAMS.MOTOR_MAX_RPM * PARAMS.MAX_LAUNCHER_POWER * PARAMS.WHEEL_CIRCUMFERENCE_INCHES)
                / 60.0;
        return ballVelocity; // No calibration factor applied
    }

    /**
     * Get minimum ball velocity at minimum launcher power (uncalibrated)
     *
     * @return Minimum ball velocity in inches per second (raw, no calibration
     *         factor)
     */
    public double getMinBallVelocityUncalibrated() {
        double ballVelocity = (PARAMS.MOTOR_MAX_RPM * PARAMS.MIN_LAUNCHER_POWER * PARAMS.WHEEL_CIRCUMFERENCE_INCHES)
                / 60.0;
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
     * Update velocity calibration factor based on vision subsystem camera Y
     * position
     * Sets calibration factor to 1.8 if cameraY is greater than 50, otherwise uses
     * default value
     * This method is called automatically from setVelocity() if vision subsystem is
     * set
     */
    private void updateCalibrationFactorFromVision() {
        if (visionSubsystem != null && visionSubsystem.hasTarget()) {
            double cameraY = visionSubsystem.getTargetY();
            if (cameraY > 85) {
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

    public double getMinLaunchAngleDegrees() {
        return PARAMS.MIN_LAUNCH_ANGLE_DEGREES;
    }

    public double getMaxLaunchAngleDegrees() {
        return PARAMS.MAX_LAUNCH_ANGLE_DEGREES;
    }

    /**
     * Get current battery voltage
     *
     * @return Current battery voltage in volts, or 0.0 if voltage sensor not
     *         available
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
     * @return true if voltage compensation is enabled and voltage sensor is
     *         available
     */
    public boolean isVoltageCompensationActive() {
        return PARAMS.ENABLE_VOLTAGE_COMPENSATION && voltageSensor != null;
    }

}