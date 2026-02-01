package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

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
    public static final String LEFT_LIFT_NAME = "leftLift";
    public static final String RIGHT_LIFT_NAME = "rightLift";

    // Motor directions
    public static final DcMotor.Direction LEFT_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction RIGHT_DIRECTION = DcMotor.Direction.FORWARD;

    // Run configuration for goBILDA 30 RPM 5202 series motors
    public static final DcMotor.RunMode RUN_MODE = DcMotor.RunMode.RUN_USING_ENCODER;
    public static final DcMotor.ZeroPowerBehavior ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    // Power constraints
    public static final double MAX_LIFT_POWER = 1.0;
    public static final double DEFAULT_TEST_POWER = 0.4;
    public static final double DEFAULT_POSITION_POWER = 1.0;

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
    private int leftTargetPosition = 0;
    private int rightTargetPosition = 0;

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

            return true;

        } catch (Exception e) {
            isInitialized = false;

            return false;
        }
    }

    private void configureMotor(DcMotorEx motor, DcMotor.Direction direction) {
        if (motor == null) {
            return;
        }

        motor.setDirection(direction);
        motor.setZeroPowerBehavior(ZERO_POWER_BEHAVIOR);
        motor.setMode(RUN_MODE);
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

        // Switch to RUN_USING_ENCODER mode for direct power control
        if (leftLiftMotor.getMode() != RUN_MODE) {
            leftLiftMotor.setMode(RUN_MODE);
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

        // Switch to RUN_USING_ENCODER mode for direct power control
        if (rightLiftMotor.getMode() != RUN_MODE) {
            rightLiftMotor.setMode(RUN_MODE);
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

        leftTargetPosition = 0;
        rightTargetPosition = 0;
    }

    // ==================== POSITION CONTROL METHODS ====================

    /**
     * Move the left lift motor to an absolute target position.
     *
     * @param targetPosition Target encoder position
     * @param power Power to use (0.0 to 1.0)
     */
    public void setLeftTargetPosition(int targetPosition, double power) {
        if (!isInitialized || leftLiftMotor == null) {
            return;
        }

        leftTargetPosition = targetPosition;
        double clippedPower = Range.clip(Math.abs(power), 0.0, MAX_LIFT_POWER);

        leftLiftMotor.setTargetPosition(targetPosition);
        leftLiftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        leftLiftMotor.setPower(clippedPower);
        currentLeftPower = clippedPower;

        logLiftData();
    }

    /**
     * Move the left lift motor to an absolute target position using default power.
     *
     * @param targetPosition Target encoder position
     */
    public void setLeftTargetPosition(int targetPosition) {
        setLeftTargetPosition(targetPosition, DEFAULT_POSITION_POWER);
    }

    /**
     * Move the left lift motor by a relative amount from its current position.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     * @param power Power to use (0.0 to 1.0)
     */
    public void moveLeftRelative(int relativeTicks, double power) {
        if (!isInitialized || leftLiftMotor == null) {
            return;
        }
        int currentPos = leftLiftMotor.getCurrentPosition();
        setLeftTargetPosition(currentPos + relativeTicks, power);
    }

    /**
     * Move the left lift motor by a relative amount using default power.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     */
    public void moveLeftRelative(int relativeTicks) {
        moveLeftRelative(relativeTicks, DEFAULT_POSITION_POWER);
    }

    /**
     * Move the right lift motor to an absolute target position.
     *
     * @param targetPosition Target encoder position
     * @param power Power to use (0.0 to 1.0)
     */
    public void setRightTargetPosition(int targetPosition, double power) {
        if (!isInitialized || rightLiftMotor == null) {
            return;
        }

        rightTargetPosition = targetPosition;
        double clippedPower = Range.clip(Math.abs(power), 0.0, MAX_LIFT_POWER);

        rightLiftMotor.setTargetPosition(targetPosition);
        rightLiftMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        rightLiftMotor.setPower(clippedPower);
        currentRightPower = clippedPower;

        logLiftData();
    }

    /**
     * Move the right lift motor to an absolute target position using default power.
     *
     * @param targetPosition Target encoder position
     */
    public void setRightTargetPosition(int targetPosition) {
        setRightTargetPosition(targetPosition, DEFAULT_POSITION_POWER);
    }

    /**
     * Move the right lift motor by a relative amount from its current position.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     * @param power Power to use (0.0 to 1.0)
     */
    public void moveRightRelative(int relativeTicks, double power) {
        if (!isInitialized || rightLiftMotor == null) {
            return;
        }
        int currentPos = rightLiftMotor.getCurrentPosition();
        setRightTargetPosition(currentPos + relativeTicks, power);
    }

    /**
     * Move the right lift motor by a relative amount using default power.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     */
    public void moveRightRelative(int relativeTicks) {
        moveRightRelative(relativeTicks, DEFAULT_POSITION_POWER);
    }

    /**
     * Move both lift motors to the same absolute target position.
     *
     * @param targetPosition Target encoder position
     * @param power Power to use (0.0 to 1.0)
     */
    public void setBothTargetPosition(int targetPosition, double power) {
        setLeftTargetPosition(targetPosition, power);
        setRightTargetPosition(targetPosition, power);
    }

    /**
     * Move both lift motors to the same absolute target position using default power.
     *
     * @param targetPosition Target encoder position
     */
    public void setBothTargetPosition(int targetPosition) {
        setBothTargetPosition(targetPosition, DEFAULT_POSITION_POWER);
    }

    /**
     * Move both lift motors by the same relative amount from their current positions.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     * @param power Power to use (0.0 to 1.0)
     */
    public void moveBothRelative(int relativeTicks, double power) {
        moveLeftRelative(relativeTicks, power);
        moveRightRelative(relativeTicks, power);
    }

    /**
     * Move both lift motors by the same relative amount using default power.
     *
     * @param relativeTicks Number of encoder ticks to move (positive = up, negative = down)
     */
    public void moveBothRelative(int relativeTicks) {
        moveBothRelative(relativeTicks, DEFAULT_POSITION_POWER);
    }

    /**
     * Switch the left motor back to encoder mode if it has reached its target.
     * Call this periodically in your OpMode loop to manage mode transitions.
     */
    public void updateLeftMotor() {
        if (!isInitialized || leftLiftMotor == null) {
            return;
        }

        if (leftLiftMotor.getMode() == DcMotor.RunMode.RUN_TO_POSITION && !leftLiftMotor.isBusy()) {
            leftLiftMotor.setPower(0.0);
            leftLiftMotor.setMode(RUN_MODE);
            currentLeftPower = 0.0;
        }
    }

    /**
     * Switch the right motor back to encoder mode if it has reached its target.
     * Call this periodically in your OpMode loop to manage mode transitions.
     */
    public void updateRightMotor() {
        if (!isInitialized || rightLiftMotor == null) {
            return;
        }

        if (rightLiftMotor.getMode() == DcMotor.RunMode.RUN_TO_POSITION && !rightLiftMotor.isBusy()) {
            rightLiftMotor.setPower(0.0);
            rightLiftMotor.setMode(RUN_MODE);
            currentRightPower = 0.0;
        }
    }

    /**
     * Update both motors, switching them back to encoder mode when they reach their targets.
     * Call this periodically in your OpMode loop to manage mode transitions.
     */
    public void update() {
        updateLeftMotor();
        updateRightMotor();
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

    public int getLeftTargetPosition() {
        return leftTargetPosition;
    }

    public int getRightTargetPosition() {
        return rightTargetPosition;
    }

    public boolean isLeftBusy() {
        return (leftLiftMotor != null) && leftLiftMotor.isBusy();
    }

    public boolean isRightBusy() {
        return (rightLiftMotor != null) && rightLiftMotor.isBusy();
    }

    public boolean isBothBusy() {
        return isLeftBusy() || isRightBusy();
    }

    public boolean isMoving() {
        double threshold = 0.01;
        return Math.abs(currentLeftPower) > threshold || Math.abs(currentRightPower) > threshold;
    }

    public String getStatus() {
        if (!isInitialized) {
            return "NOT INITIALIZED";
        }
        if (isBothBusy()) {
            return "MOVING TO POSITION";
        }
        if (isMoving()) {
            return "MOVING";
        }
        return "STOPPED";
    }

    public String getDetailedStatus() {
        if (!isInitialized) {
            return "NOT INITIALIZED";
        }

        StringBuilder status = new StringBuilder();
        status.append("Left: pos=").append(getLeftPosition())
              .append(", target=").append(getLeftTargetPosition())
              .append(", busy=").append(isLeftBusy())
              .append(", power=").append(String.format("%.2f", getLeftPower()));

        status.append(" | Right: pos=").append(getRightPosition())
              .append(", target=").append(getRightTargetPosition())
              .append(", busy=").append(isRightBusy())
              .append(", power=").append(String.format("%.2f", getRightPower()));

        return status.toString();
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
    }


}