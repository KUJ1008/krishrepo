/* Copyright (c) 2023 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this list
 * of conditions and the following disclaimer in the documentation and/or other
 * materials provided with the distribution.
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
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.testopmode;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.SwitchableLight;

/**
 * This OpMode demonstrates ball color detection using a color sensor and 
 * RGB indicator light control for green and purple balls.
 * 
 * Control Scheme:
 * - A Button: Toggle color detection on/off
 * - B Button: Toggle RGB light on/off
 * - X Button: Cycle through different light patterns
 * - Y Button: Reset to default settings
 * - Right Bumper: Increase color sensor gain
 * - Left Bumper: Decrease color sensor gain
 * - D-Pad Up: Switch to GREEN detection mode
 * - D-Pad Down: Switch to PURPLE detection mode  
 * - D-Pad Left: Switch to BOTH colors detection mode
 * - D-Pad Right: Switch to AUTO detection mode
 * 
 * Features:
 * - Real-time color detection with HSV analysis
 * - Configurable color ranges for green and purple
 * - RGB indicator light shows detected color
 * - Multiple detection modes and light patterns
 * - Comprehensive telemetry with color values
 * - Gain adjustment for different lighting conditions
 * 
 * Hardware Requirements:
 * - One NormalizedColorSensor named "colorSensor" in robot configuration
 * - One Servo named "rgbLight" in robot configuration (PWM controlled RGB light)
 */
@TeleOp(name="Ball Color Detection", group = "Sensor")
@Disabled
public class BallColorDetectionOpMode extends LinearOpMode {
    
    // Hardware declarations
    private NormalizedColorSensor colorSensor = null;
    private Servo rgbLight = null;
    
    // Color detection variables
    private float gain = 2.0f;  // Color sensor gain
    private final float gainIncrement = 0.1f;
    private final float minGain = 1.0f;
    private final float maxGain = 5.0f;
    
    // Color ranges (HSV values)
    private static final float GREEN_HUE_MIN = 90.0f;   // Green hue minimum
    private static final float GREEN_HUE_MAX = 180.0f;  // Green hue maximum
    private static final float PURPLE_HUE_MIN = 225.0f; // Purple hue minimum
    private static final float PURPLE_HUE_MAX = 350.0f; // Purple hue maximum
    private static final float MIN_SATURATION = 0f;   // Minimum saturation to consider
    private static final float MIN_VALUE = 0f;        // Minimum brightness to consider
    
    // Detection modes
    private enum DetectionMode {
        GREEN_ONLY,
        PURPLE_ONLY, 
        BOTH_COLORS,
        AUTO
    }
    
    private DetectionMode currentMode = DetectionMode.AUTO;
    
    // RGB Light patterns and positions (adjust these based on your specific RGB light)
    private static final double LIGHT_OFF = 0.0;        // Light off
    private static final double LIGHT_GREEN = 0.472;     // Green color
    private static final double LIGHT_PURPLE = 0.722;    // Purple color
    private static final double LIGHT_WHITE = 1.0;      // White/neutral
    private static final double LIGHT_RED = 0.277;        // Red (error/unknown)
    
    // Light patterns
    private enum LightPattern {
        SOLID_COLOR,
        BLINKING,
        RAINBOW_CYCLE,
        OFF
    }
    
    private LightPattern currentPattern = LightPattern.SOLID_COLOR;
    private long lastBlinkTime = 0;
    private boolean blinkState = false;
    private final long BLINK_INTERVAL = 500; // milliseconds
    
    // State variables
    private boolean detectionEnabled = true;
    private boolean lightEnabled = true;
    private String lastDetectedColor = "None";
    private double lastLightPosition = LIGHT_OFF;
    
    // Previous button states for edge detection
    private boolean prevAButton = false;
    private boolean prevBButton = false;
    private boolean prevXButton = false;
    private boolean prevYButton = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;
    private boolean prevDpadLeft = false;
    private boolean prevDpadRight = false;
    private boolean prevRightBumper = false;
    private boolean prevLeftBumper = false;
    
    // HSV values array
    private final float[] hsvValues = new float[3];
    
    @Override
    public void runOpMode() {
        // Initialize hardware
        initializeHardware();
        
        // Wait for driver to press START
        displayStartupTelemetry();
        waitForStart();
        
        // Main loop
        while (opModeIsActive()) {
            // Handle button controls
            handleButtonControls();
            
            // Handle gain adjustment
            handleGainControl();
            
            // Perform color detection if enabled
            if (detectionEnabled) {
                performColorDetection();
            }
            
            // Update RGB light
            updateRGBLight();
            
            // Update telemetry
            updateTelemetry();
            
            sleep(20); // Small delay to prevent overwhelming the system
        }
        
        // Cleanup
        cleanup();
    }
    
    /**
     * Initialize hardware components
     */
    private void initializeHardware() {
        // Initialize color sensor
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        if (colorSensor == null) {
            telemetry.addData("ERROR", "Color sensor not found!");
            telemetry.update();
            return;
        }
        
        // Enable light if sensor supports it
        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight) colorSensor).enableLight(true);
        }
        
        // Initialize RGB light
        rgbLight = hardwareMap.get(Servo.class, "rgbLight");
        if (rgbLight == null) {
            telemetry.addData("ERROR", "RGB light not found!");
            telemetry.update();
            return;
        }
        
        // Set initial sensor gain
        colorSensor.setGain(gain);
        
        // Set initial light position
        rgbLight.setPosition(LIGHT_OFF);
        lastLightPosition = LIGHT_OFF;
    }
    
    /**
     * Display startup telemetry
     */
    private void displayStartupTelemetry() {
        telemetry.addData("Ball Color Detection", "Ready!");
        telemetry.addData("Detection Status", detectionEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Light Status", lightEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Detection Mode", currentMode.toString());
        telemetry.addData("Light Pattern", currentPattern.toString());
        telemetry.addData("Gain", "%.2f", gain);
        telemetry.addData("Controls", "A: Toggle Detection | B: Toggle Light | X: Cycle Pattern");
        telemetry.addData("Mode Controls", "DPad: Switch Modes | Y: Reset | Bumpers: Adjust Gain");
        telemetry.update();
    }
    
    /**
     * Handle button controls
     */
    private void handleButtonControls() {
        boolean currentAButton = gamepad1.a;
        boolean currentBButton = gamepad1.b;
        boolean currentXButton = gamepad1.x;
        boolean currentYButton = gamepad1.y;
        boolean currentDpadUp = gamepad1.dpad_up;
        boolean currentDpadDown = gamepad1.dpad_down;
        boolean currentDpadLeft = gamepad1.dpad_left;
        boolean currentDpadRight = gamepad1.dpad_right;
        
        // Toggle detection with A button
        if (currentAButton && !prevAButton) {
            detectionEnabled = !detectionEnabled;
        }
        
        // Toggle light with B button
        if (currentBButton && !prevBButton) {
            lightEnabled = !lightEnabled;
        }
        
        // Cycle light pattern with X button
        if (currentXButton && !prevXButton) {
            cycleLightPattern();
        }
        
        // Reset with Y button
        if (currentYButton && !prevYButton) {
            resetToDefaults();
        }
        
        // Mode switching with D-Pad
        if (currentDpadUp && !prevDpadUp) {
            currentMode = DetectionMode.GREEN_ONLY;
        } else if (currentDpadDown && !prevDpadDown) {
            currentMode = DetectionMode.PURPLE_ONLY;
        } else if (currentDpadLeft && !prevDpadLeft) {
            currentMode = DetectionMode.BOTH_COLORS;
        } else if (currentDpadRight && !prevDpadRight) {
            currentMode = DetectionMode.AUTO;
        }
        
        // Update previous states
        prevAButton = currentAButton;
        prevBButton = currentBButton;
        prevXButton = currentXButton;
        prevYButton = currentYButton;
        prevDpadUp = currentDpadUp;
        prevDpadDown = currentDpadDown;
        prevDpadLeft = currentDpadLeft;
        prevDpadRight = currentDpadRight;
    }
    
    /**
     * Handle gain adjustment with bumpers
     */
    private void handleGainControl() {
        boolean currentRightBumper = gamepad1.right_bumper;
        boolean currentLeftBumper = gamepad1.left_bumper;
        
        // Adjust gain based on bumpers (edge detection to prevent continuous incrementing)
        if (currentRightBumper && !prevRightBumper) {
            gain += gainIncrement;
        } else if (currentLeftBumper && !prevLeftBumper) {
            gain -= gainIncrement;
        }
        
        // Clamp gain values
        gain = Math.max(minGain, Math.min(maxGain, gain));
        
        // Apply gain to sensor
        colorSensor.setGain(gain);
        
        // Update previous states
        prevRightBumper = currentRightBumper;
        prevLeftBumper = currentLeftBumper;
    }
    
    /**
     * Perform color detection
     */
    private void performColorDetection() {
        // Get normalized colors from sensor
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        
        // Convert to HSV
        Color.colorToHSV(colors.toColor(), hsvValues);
        
        // Extract HSV values
        float hue = hsvValues[0];
        float saturation = hsvValues[1];
        float value = hsvValues[2];
        
        // Check if color is bright enough and saturated enough
        if (value < MIN_VALUE || saturation < MIN_SATURATION) {
            lastDetectedColor = "Too Dark/Unsaturated";
            return;
        }
        
        // Determine color based on current mode
        String detectedColor = detectColor(hue, saturation, value);
        lastDetectedColor = detectedColor;
    }
    
    /**
     * Detect color based on hue value and current mode
     */
    private String detectColor(float hue, float saturation, float value) {
        switch (currentMode) {
            case GREEN_ONLY:
                if (isGreen(hue)) {
                    return "Green";
                } else {
                    return "Not Green";
                }
                
            case PURPLE_ONLY:
                if (isPurple(hue)) {
                    return "Purple";
                } else {
                    return "Not Purple";
                }
                
            case BOTH_COLORS:
                if (isGreen(hue)) {
                    return "Green";
                } else if (isPurple(hue)) {
                    return "Purple";
                } else {
                    return "Other Color";
                }
                
            case AUTO:
            default:
                if (isGreen(hue)) {
                    return "Green";
                } else if (isPurple(hue)) {
                    return "Purple";
                } else {
                    return "Unknown Color";
                }
        }
    }
    
    /**
     * Check if hue indicates green color
     */
    private boolean isGreen(float hue) {
        return (hue >= GREEN_HUE_MIN && hue <= GREEN_HUE_MAX);
    }
    
    /**
     * Check if hue indicates purple color
     */
    private boolean isPurple(float hue) {
        return (hue >= PURPLE_HUE_MIN && hue <= PURPLE_HUE_MAX);
    }
    
    /**
     * Update RGB light based on detected color and pattern
     */
    private void updateRGBLight() {
        if (!lightEnabled) {
            rgbLight.setPosition(LIGHT_OFF);
            lastLightPosition = LIGHT_OFF;
            return;
        }
        
        double lightPosition = calculateLightPosition();
        
        // Apply pattern effects
        switch (currentPattern) {
            case SOLID_COLOR:
                rgbLight.setPosition(lightPosition);
                break;
                
            case BLINKING:
                long currentTime = System.currentTimeMillis();
                if (currentTime - lastBlinkTime >= BLINK_INTERVAL) {
                    blinkState = !blinkState;
                    lastBlinkTime = currentTime;
                }
                double blinkPosition = blinkState ? lightPosition : LIGHT_OFF;
                rgbLight.setPosition(blinkPosition);
                break;
                
            case RAINBOW_CYCLE:
                // Simple rainbow cycle (you can enhance this)
                long cycleTime = System.currentTimeMillis() / 1000; // seconds
                double rainbowPosition = (cycleTime % 10) / 10.0; // 10 second cycle
                rgbLight.setPosition(rainbowPosition);
                break;
                
            case OFF:
            default:
                rgbLight.setPosition(LIGHT_OFF);
                break;
        }
        
        lastLightPosition = lightPosition;
    }
    
    /**
     * Calculate light position based on detected color
     */
    private double calculateLightPosition() {
        switch (lastDetectedColor) {
            case "Green":
                return LIGHT_GREEN;
            case "Purple":
                return LIGHT_PURPLE;
            case "Unknown Color":
            case "Other Color":
                return LIGHT_WHITE;
            case "Too Dark/Unsaturated":
                return LIGHT_OFF;
            default:
                return LIGHT_RED; // Error state
        }
    }
    
    /**
     * Cycle through light patterns
     */
    private void cycleLightPattern() {
        switch (currentPattern) {
            case SOLID_COLOR:
                currentPattern = LightPattern.BLINKING;
                break;
            case BLINKING:
                currentPattern = LightPattern.RAINBOW_CYCLE;
                break;
            case RAINBOW_CYCLE:
                currentPattern = LightPattern.OFF;
                break;
            case OFF:
            default:
                currentPattern = LightPattern.SOLID_COLOR;
                break;
        }
    }
    
    /**
     * Reset to default settings
     */
    private void resetToDefaults() {
        detectionEnabled = true;
        lightEnabled = true;
        currentMode = DetectionMode.AUTO;
        currentPattern = LightPattern.SOLID_COLOR;
        gain = 2.0f;
        colorSensor.setGain(gain);
        lastDetectedColor = "None";
        lastLightPosition = LIGHT_OFF;
        rgbLight.setPosition(LIGHT_OFF);
    }
    
    /**
     * Update telemetry with current status
     */
    private void updateTelemetry() {
        // Status information
        telemetry.addData("Detection Status", detectionEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Light Status", lightEnabled ? "ENABLED" : "DISABLED");
        telemetry.addData("Detection Mode", currentMode.toString());
        telemetry.addData("Light Pattern", currentPattern.toString());
        
        // Color sensor data
        telemetry.addData("Gain", "%.2f", gain);
        telemetry.addData("Detected Color", lastDetectedColor);
        
        // HSV values (only show if detection is enabled)
        if (detectionEnabled) {
            telemetry.addData("Hue", "%.1f°", hsvValues[0]);
            telemetry.addData("Saturation", "%.3f", hsvValues[1]);
            telemetry.addData("Value", "%.3f", hsvValues[2]);
        }
        
        // RGB values
        NormalizedRGBA colors = colorSensor.getNormalizedColors();
        telemetry.addData("Red", "%.3f", colors.red);
        telemetry.addData("Green", "%.3f", colors.green);
        telemetry.addData("Blue", "%.3f", colors.blue);
        
        // Light information
        telemetry.addData("Light Position", "%.3f", lastLightPosition);
        
        // Control reminders
        telemetry.addLine();
        telemetry.addData("Controls", "A: Toggle Detection | B: Toggle Light | X: Cycle Pattern");
        telemetry.addData("Mode Controls", "DPad: Switch Modes | Y: Reset | Bumpers: Adjust Gain");
        
        telemetry.update();
    }
    
    /**
     * Cleanup resources
     */
    private void cleanup() {
        // Turn off RGB light
        if (rgbLight != null) {
            rgbLight.setPosition(LIGHT_OFF);
        }
        
        // Disable color sensor light if possible
        if (colorSensor instanceof SwitchableLight) {
            ((SwitchableLight) colorSensor).enableLight(false);
        }
    }
}
