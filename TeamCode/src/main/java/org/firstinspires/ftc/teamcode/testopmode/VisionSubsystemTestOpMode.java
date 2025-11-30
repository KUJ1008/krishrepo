package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * VisionSubsystemTestOpMode - Simple test for VisionSubsystem
 * 
 * Controls:
 * - D-Pad Up: Set desired tag ID to 1
 * - D-Pad Down: Set desired tag ID to 2  
 * - D-Pad Left: Set desired tag ID to 3
 * - D-Pad Right: Set desired tag ID to 4
 * - A Button: Set to detect any tag (ID = -1)
 * - B Button: Set to detect tag ID 5
 * - X Button: Set to detect tag ID 6
 * - Y Button: Set to detect tag ID 7
 */
@TeleOp(name="Vision Test", group = "Test")
@Disabled
public class VisionSubsystemTestOpMode extends LinearOpMode {
    
    // Format constants
    private static final String DEGREES_FORMAT = "%.2f°";
    private static final String INCHES_FORMAT = "%.2f in";
    
    @Override
    public void runOpMode() {
        VisionSubsystem visionSubsystem = new VisionSubsystem();
        
        if (!visionSubsystem.init(hardwareMap)) {
            telemetry.addData("ERROR", "Failed to initialize vision system!");
            telemetry.update();
            sleep(3000);
            return;
        }
        
        telemetry.addData("Vision Test", "Ready!");
        telemetry.addData("Controls", "D-Pad: Set tag ID, A: Any tag, B/X/Y: Tags 5/6/7");
        telemetry.update();
        waitForStart();
        
        while (opModeIsActive()) {
            visionSubsystem.update();
            handleControls(visionSubsystem);
            displayVisionData(visionSubsystem);
            telemetry.update();
        }
        
        visionSubsystem.close();
    }
    
    /**
     * Handle gamepad controls for setting desired tag ID
     */
    private void handleControls(VisionSubsystem visionSubsystem) {
        // D-Pad controls for common tag IDs
        if (gamepad1.dpad_up) {
            visionSubsystem.setDesiredTagId(1);
        }
        if (gamepad1.dpad_down) {
            visionSubsystem.setDesiredTagId(2);
        }
        if (gamepad1.dpad_left) {
            visionSubsystem.setDesiredTagId(3);
        }
        if (gamepad1.dpad_right) {
            visionSubsystem.setDesiredTagId(4);
        }
        
        // Button controls for additional tag IDs
        if (gamepad1.a) {
            visionSubsystem.setDesiredTagId(-1); // Any tag
        }
        if (gamepad1.b) {
            visionSubsystem.setDesiredTagId(5);
        }
        if (gamepad1.x) {
            visionSubsystem.setDesiredTagId(6);
        }
        if (gamepad1.y) {
            visionSubsystem.setDesiredTagId(7);
        }
    }
    
    /**
     * Display vision system data and target information
     */
    private void displayVisionData(VisionSubsystem visionSubsystem) {
        telemetry.addData("=== VISION STATUS ===", "");
        telemetry.addData("Initialized", visionSubsystem.isInitialized());
        telemetry.addData("Has Target", visionSubsystem.hasTarget());
        
        if (visionSubsystem.hasTarget()) {
            telemetry.addData("Target ID", visionSubsystem.getTargetId());
            telemetry.addData("Target Name", visionSubsystem.getTargetName());
            telemetry.addData("Bearing", DEGREES_FORMAT, visionSubsystem.getTargetBearing());
            telemetry.addData("Range", INCHES_FORMAT, visionSubsystem.getTargetRange());
            telemetry.addData("Elevation", DEGREES_FORMAT, visionSubsystem.getTargetElevation());
            telemetry.addData("Yaw", DEGREES_FORMAT, visionSubsystem.getTargetYaw());
            telemetry.addData("X Position", INCHES_FORMAT, visionSubsystem.getTargetX());
            telemetry.addData("Y Position", INCHES_FORMAT, visionSubsystem.getTargetY());
            telemetry.addData("Z Position", INCHES_FORMAT, visionSubsystem.getTargetZ());
        } else {
            telemetry.addData("No Target", "Detected");
        }
    }
}
