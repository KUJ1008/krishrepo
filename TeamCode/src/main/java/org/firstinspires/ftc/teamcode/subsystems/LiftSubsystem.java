package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import java.util.HashMap;
import java.util.Map;

/**
 * LiftSubsystem - Manages a dual-motor lift driven by two goBILDA 30 RPM motors.
 *
 * Responsibilities:
 * - Initialize and configure independent left/right lift motors
 * - Provide per-motor jog controls for bench testing
 * - Provide synchronized controls for normal operation
 * - Offer telemetry on lift power, position, and velocity
 */
public class LiftSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    // Hardware names (update to match Robot Configuration if needed)
    public static final String LEFT_LIFT_NAME = "liftLeft";
    public static final String RIGHT_LIFT_NAME = "liftRight";

    // Motor directions
    public static final DcMotor.Direction LEFT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction RIGHT_DIRECTION = DcMotor.Direction.REVERSE;

    // Run configuration for goBILDA 30 RPM 5202 series motors
    public static final DcMotor.RunMode RUN_MODE = DcMotor.RunMode.RUN_USING_ENCODER;
    public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    // Power constraints
    public static final double MAX_LIFT_POWER = 1.0;
    public static final double DEFAULT_TEST_POWER = 0.4;

    // Logging configuration
    private static final String SUBSYSTEM_NAME = "LiftSubsystem";
    private static final long LOG_INTERVAL_MS = 100; // Log every 100 ms

    // ==================== HARDWARE COMPONENTS ====================

    private DcMotorEx leftLiftMotor;
    private DcMotorEx rightLiftMotor;
    private boolean isInitialized = false;

    // ==================== STATE VARIABLES ====================

    private double currentLeftPower = 0.0;
    private double currentRightPower = 0.0;
    private long lastLogTimestamp = 0;

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the lift subsystem.
     *
     * @param hardwareMap Hardware map provided by the OpMode
     * @return true if initialization succeeded, false otherwise
     */
    public boolean init(HardwareMap hardwareMap) {
        try {
            leftLiftMotor = hardwareMap.get(DcMotorEx.class, LEFT_LIFT_NAME);
            rightLiftMotor = hardwareMap.get(DcMotorEx.class, RIGHT_LIFT_NAME);

            configureMotor(leftLiftMotor, LEFT_DIRECTION);
            configureMotor(rightLiftMotor, RIGHT_DIRECTION);

            stopAll();

            isInitialized = true;
            DataLogger.logInfo(SUBSYSTEM_NAME, "Lift subsystem initialized successfully", DataLogger.DataType.STATUS);
            return true;

        } catch (Exception e) {
            isInitialized = false;
            DataLogger.logError(SUBSYSTEM_NAME, "Failed to initialize lift subsystem", e);
            return false;
        }
    }

    private void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        if (motor == null) {
            return;
        }

    }

    // ==================== CONTROL METHODS ====================

    /**
     * Set power for the left lift motor.
     *
     * @param power Desired power (-1.0 to 1.0)
     */
    public void setLeftPower(double power) {
        if (!isInitialized || leftLiftMotor == null) {
            return;
        }

        currentLeftPower = Range.clip(power, -MAX_LIFT_POWER, MAX_LIFT_POWER);
        leftLiftMotor.setPower(currentLeftPower);
        logLiftData();
    }

    /**
     * Set power for the right lift motor.
     *
     * @param power Desired power (-1.0 to 1.0)
     */
    public void setRightPower(double power) {
        if (!isInitialized || rightLiftMotor == null) {
            return;
        }

        currentRightPower = Range.clip(power, -MAX_LIFT_POWER, MAX_LIFT_POWER);
        rightLiftMotor.setPower(currentRightPower);
        logLiftData();
    }

    /**
     * Set both lift motors to the same power.
     *
     * @param power Desired power (-1.0 to 1.0)
     */
    public void setBothPower(double power) {
        setBothPower(power, power);
    }

    /**
     * Set both lift motors with individual power values.
     *
     * @param leftPower  Left motor power (-1.0 to 1.0)
     * @param rightPower Right motor power (-1.0 to 1.0)
     */
    public void setBothPower(double leftPower, double rightPower) {
        setLeftPower(leftPower);
        setRightPower(rightPower);
    }

    // ----- Independent controls (useful for testing) -----

    public void moveLeftUp(double power) {
        setLeftPower(Math.abs(power));
    }

    public void moveLeftDown(double power) {
        setLeftPower(-Math.abs(power));
    }

    public void moveRightUp(double power) {
        setRightPower(Math.abs(power));
    }

    public void moveRightDown(double power) {
        setRightPower(-Math.abs(power));
    }

    // ----- Synchronized controls -----

    public void moveBothUp(double power) {
        double clipped = Math.abs(power);
        setBothPower(clipped);
    }

    public void moveBothDown(double power) {
        double clipped = Math.abs(power);
        setBothPower(-clipped);
    }

    /**
     * Stops the left lift motor.
     */
    public void stopLeft() {
        setLeftPower(0.0);
    }

    /**
     * Stops the right lift motor.
     */
    public void stopRight() {
        setRightPower(0.0);
    }

    /**
     * Stops both lift motors.
     */
    public void stopAll() {
        if (leftLiftMotor != null) {
            leftLiftMotor.setPower(0.0);
        }
        if (rightLiftMotor != null) {
            rightLiftMotor.setPower(0.0);
        }
        currentLeftPower = 0.0;
        currentRightPower = 0.0;
        logLiftData();
    }

    /**
     * Reset both motor encoders and re-apply run modes.
     */
    public void resetEncoders() {
        if (!isInitialized) {
            return;
        }

        if (leftLiftMotor != null) {
            leftLiftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            leftLiftMotor.setMode(RUN_MODE);
        }

        if (rightLiftMotor != null) {
            rightLiftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightLiftMotor.setMode(RUN_MODE);
        }
    }

    // ==================== QUERY METHODS ====================

    public boolean isInitialized() {
        return isInitialized;
    }

    public double getLeftPower() {
        return currentLeftPower;
    }

    public double getRightPower() {
        return currentRightPower;
    }

    public int getLeftPosition() {
        return (leftLiftMotor != null) ? leftLiftMotor.getCurrentPosition() : 0;
    }

    public int getRightPosition() {
        return (rightLiftMotor != null) ? rightLiftMotor.getCurrentPosition() : 0;
    }

    public double getLeftVelocity() {
        return (leftLiftMotor != null) ? leftLiftMotor.getVelocity() : 0.0;
    }

    public double getRightVelocity() {
        return (rightLiftMotor != null) ? rightLiftMotor.getVelocity() : 0.0;
    }

    public boolean isMoving() {
        double threshold = 0.01;
        return Math.abs(currentLeftPower) > threshold || Math.abs(currentRightPower) > threshold;
    }

    public String getStatus() {
        if (!isInitialized) {
            return "NOT INITIALIZED";
        }
        if (isMoving()) {
            return "MOVING";
        }
        return "STOPPED";
    }

    public double getDefaultTestPower() {
        return DEFAULT_TEST_POWER;
    }

    // ==================== TELEMETRY ====================

    private void logLiftData() {
        if (!isInitialized) {
            return;
        }

        long now = System.currentTimeMillis();
        if (now - lastLogTimestamp < LOG_INTERVAL_MS) {
            return;
        }
        lastLogTimestamp = now;

        Map<String, Object> fields = new HashMap<>();
        fields.put("left_power", currentLeftPower);
        fields.put("right_power", currentRightPower);
        fields.put("left_position", getLeftPosition());
        fields.put("right_position", getRightPosition());
        fields.put("left_velocity", getLeftVelocity());
        fields.put("right_velocity", getRightVelocity());

        Map<String, String> tags = new HashMap<>();
        tags.put("status", getStatus());

        DataLogger.logTelemetry(SUBSYSTEM_NAME, "lift_telemetry", fields, tags);
    }
}

