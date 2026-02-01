package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * StatusSubsystem - Manages status indicators and feedback
 *
 * Responsibilities:
 * - Control RGB light servo for visual feedback
 * - Provide status indication (target detected, ready to fire, etc.)
 * - Support different light colors/patterns for different states
 */
public class StatusSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    // RGB Light positions (servo-based RGB light strip controller)
    public static final double LIGHT_OFF = 0.0;
    public static final double LIGHT_YELLOW = 0.36; // Target detected
    public static final double LIGHT_GREEN = 0.5; // Ready to fire
    public static final double LIGHT_ORANGE = 0.3; // Error/warning
    public static final double LIGHT_PURPLE = 0.72; // Manual mode
    public static final double LIGHT_RED = 0.28; // Red alliance
    public static final double LIGHT_BLUE = 0.8; // Blue alliance

    public static final String HARDWARE_NAME = "rgbLight";

    // ==================== HARDWARE COMPONENTS ====================

    private Servo rgbLight = null;
    private boolean isInitialized = false;

    // ==================== STATE VARIABLES ====================

    private double currentPosition = 0.0;
    private LightState currentState = LightState.OFF;

    // ==================== LIGHT STATES ====================

    public enum LightState {
        OFF,
        TARGET_DETECTED,
        READY_TO_FIRE,
        ERROR,
        MANUAL_MODE,
        RED_ALLIANCE,
        BLUE_ALLIANCE,
        LIFT_ENABLED
    }

    // ==================== CONSTRUCTOR ====================

    /**
     * Create a StatusSubsystem with default parameters
     */
    public StatusSubsystem() {
        // Use default values
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the status subsystem
     *
     * @param hardwareMap The robot's hardware map
     * @return true if initialization successful
     */
    public boolean init(HardwareMap hardwareMap) {
        try {
            rgbLight = hardwareMap.get(Servo.class, HARDWARE_NAME);
            rgbLight.setPosition(LIGHT_OFF);
            currentPosition = LIGHT_OFF;
            currentState = LightState.OFF;

            isInitialized = true;
            return true;

        } catch (Exception e) {
            isInitialized = false;
            return false;
        }
    }

    // ==================== CONTROL METHODS ====================

    /**
     * Set the light state
     *
     * @param state The desired light state
     */
    public void setState(LightState state) {
        if (!isInitialized || rgbLight == null)
            return;

        currentState = state;

        switch (state) {
            case OFF:
                currentPosition = LIGHT_OFF;
                break;
            case TARGET_DETECTED:
                currentPosition = LIGHT_YELLOW;
                break;
            case READY_TO_FIRE:
                currentPosition = LIGHT_GREEN;
                break;
            case ERROR:
                currentPosition = LIGHT_ORANGE;
                break;
            case MANUAL_MODE:
                currentPosition = LIGHT_PURPLE;
                break;
            case RED_ALLIANCE:
                currentPosition = LIGHT_RED;
                break;
            case BLUE_ALLIANCE:
                currentPosition = LIGHT_BLUE;
                break;
            case LIFT_ENABLED:
                currentPosition = LIGHT_ORANGE;
                break;
        }

        rgbLight.setPosition(currentPosition);
    }

    /**
     * Turn light off
     */
    public void off() {
        setState(LightState.OFF);
    }

    /**
     * Indicate target detected (yellow)
     */
    public void targetDetected() {
        setState(LightState.TARGET_DETECTED);
    }

    /**
     * Indicate ready to fire (green)
     */
    public void readyToFire() {
        setState(LightState.READY_TO_FIRE);
    }

    /**
     * Indicate error or warning (red)
     */
    public void error() {
        setState(LightState.ERROR);
    }

    /**
     * Indicate manual mode (blue)
     */
    public void manualMode() {
        setState(LightState.MANUAL_MODE);
    }

    /**
     * Indicate red alliance selection (red)
     */
    public void redAlliance() {
        setState(LightState.RED_ALLIANCE);
    }
    public void liftEnable() {
        setState(LightState.LIFT_ENABLED);
    }
    /**
     * Indicate blue alliance selection (blue)
     */
    public void blueAlliance() {
        setState(LightState.BLUE_ALLIANCE);
    }

    /**
     * Set light position directly (for custom colors)
     *
     * @param position Servo position (0.0 to 1.0)
     */
    public void setPosition(double position) {
        if (!isInitialized || rgbLight == null)
            return;

        currentPosition = position;
        rgbLight.setPosition(position);
    }

    // ==================== QUERY METHODS ====================

    /**
     * Get current light state
     */
    public LightState getState() {
        return currentState;
    }

    /**
     * Get current servo position
     */
    public double getPosition() {
        return currentPosition;
    }

    /**
     * Check if status subsystem is initialized
     */
    public boolean isInitialized() {
        return isInitialized;
    }

    /**
     * Get light state as a string
     */
    public String getStatusString() {
        if (!isInitialized)
            return "NOT INITIALIZED";

        switch (currentState) {
            case OFF:
                return "OFF";
            case TARGET_DETECTED:
                return "TARGET DETECTED (Yellow)";
            case READY_TO_FIRE:
                return "READY TO FIRE (Green)";
            case ERROR:
                return "ERROR (Orange)";
            case MANUAL_MODE:
                return "MANUAL MODE (Purple)";
            case RED_ALLIANCE:
                return "RED ALLIANCE (Red)";
            case BLUE_ALLIANCE:
                return "BLUE ALLIANCE (Blue)";
            default:
                return "UNKNOWN";
        }
    }
}
