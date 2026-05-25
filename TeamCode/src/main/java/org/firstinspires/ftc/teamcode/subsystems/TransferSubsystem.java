package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * TransferSubsystem - Manages ball transfer/conveyor mechanism
 * Responsibilities:
 * - Control conveyor servo motor
 * - Provide forward/reverse/stop functionality
 * - Transfer balls from intake to launcher
 */
@Config
public class TransferSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    public static final double MAX_CONVEYOR_SPEED = 1.0;
    public double FORWARD_CONVEYOR_SPEED = 0.3;
    public double BACKWARD_CONVEYOR_SPEED = 0.4;
    public static final CRServo.Direction SERVO_DIRECTION_FORWARD = CRServo.Direction.FORWARD;
    public static final CRServo.Direction SERVO_DIRECTION_REVERSE = CRServo.Direction.REVERSE;
    public static final String HARDWARE_NAME_LEFT = "conveyorServoLeft";

    public static final String HARDWARE_NAME_RIGHT = "conveyorServoRight";

    // ==================== HARDWARE COMPONENTS ====================

    private CRServo conveyorServoLeft = null;

    private CRServo conveyorServoRight = null;
    private boolean isInitialized = false;

    // ==================== STATE VARIABLES ====================

    private double currentPower = 0.0;
    private boolean isRunning = false;

    // ==================== CONSTRUCTOR ====================

    /**
     * Create a TransferSubsystem with default parameters
     */
    public TransferSubsystem() {
        // Use default values
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the transfer subsystem
     *
     * @param hardwareMap The robot's hardware map
     * @return true if initialization successful
     */
    public boolean init(HardwareMap hardwareMap) {
        try {
            conveyorServoLeft = hardwareMap.get(CRServo.class, HARDWARE_NAME_LEFT);
            conveyorServoLeft.setDirection(SERVO_DIRECTION_REVERSE);
            conveyorServoLeft.setPower(0.0);
            conveyorServoRight = hardwareMap.get(CRServo.class, HARDWARE_NAME_RIGHT);
            conveyorServoRight.setDirection(SERVO_DIRECTION_FORWARD);
            conveyorServoRight.setPower(0.0);

            isInitialized = true;
            return true;

        } catch (Exception e) {
            isInitialized = false;
            return false;
        }
    }

    // ==================== CONTROL METHODS ====================

    /**
     * Start conveyor forward at specified power
     *
     * @param power Power level (0.0 to 1.0, will be scaled to maxConveyorSpeed)
     */
    public void forward(double power) {
        if (!isInitialized || conveyorServoLeft == null || conveyorServoRight == null)
            return;

        power = Range.clip(power, 0.0, 1.0);
        currentPower = power * MAX_CONVEYOR_SPEED;
        conveyorServoLeft.setPower(currentPower);
        conveyorServoRight.setPower(currentPower);
        isRunning = currentPower > 0.05;
    }

    /**
     * Start conveyor forward at maximum speed
     */
    public void forward() {
        forward(FORWARD_CONVEYOR_SPEED);
    }

    /**
     * Reverse conveyor at specified power
     *
     * @param power Power level (0.0 to 1.0, will be scaled to maxConveyorSpeed)
     */
    public void reverse(double power) {
        if (!isInitialized || conveyorServoLeft == null || conveyorServoRight == null)
            return;

        power = Range.clip(power, 0.0, 1.0);
        currentPower = -power * MAX_CONVEYOR_SPEED;
        conveyorServoLeft.setPower(currentPower);
        conveyorServoRight.setPower(currentPower);
        isRunning = Math.abs(currentPower) > 0.05;
    }

    /**
     * Reverse conveyor at maximum speed
     */
    public void reverse() {
        reverse(BACKWARD_CONVEYOR_SPEED);
    }

    /**
     * Stop the conveyor
     */
    public void stop() {
        if (!isInitialized || conveyorServoLeft == null || conveyorServoRight == null)
            return;

        currentPower = 0.0;
        conveyorServoLeft.setPower(0.0);
        conveyorServoRight.setPower(0.0);
        isRunning = false;
    }

    /**
     * Set conveyor power directly (-1.0 to 1.0)
     * Negative = reverse, Positive = forward
     *
     * @param power Power level (-1.0 to 1.0)
     */
    public void setPower(double power) {
        if (!isInitialized || conveyorServoLeft == null || conveyorServoRight == null)
            return;

        power = Range.clip(power, -1.0, 1.0);
        currentPower = power * MAX_CONVEYOR_SPEED;
        conveyorServoLeft.setPower(currentPower);
        conveyorServoRight.setPower(currentPower);
        isRunning = Math.abs(currentPower) > 0.05;
    }

    // ==================== QUERY METHODS ====================

    /**
     * Check if conveyor is currently running
     */
    public boolean isRunning() {
        return isRunning;
    }

    /**
     * Get current conveyor power
     */
    public double getPower() {
        return currentPower;
    }

    /**
     * Check if conveyor is initialized
     */
    public boolean isInitialized() {
        return isInitialized;
    }

    /**
     * Get conveyor status as a string
     */
    public String getStatus() {
        if (!isInitialized)
            return "NOT INITIALIZED";
        if (currentPower > 0.05)
            return "FORWARD";
        if (currentPower < -0.05)
            return "REVERSE";
        return "STOPPED";
    }
}