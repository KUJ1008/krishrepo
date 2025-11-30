package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;

/**
 * TransferSubsystemTestOpMode - Simple test for TransferSubsystem
 * 
 * Controls:
 * - Right Trigger: Forward transfer
 * - Left Trigger: Reverse transfer  
 * - A Button: Forward at full speed
 * - B Button: Reverse at full speed
 * - X Button: Stop transfer
 */
@TeleOp(name="Transfer Test", group = "Test")
@Disabled
public class TransferSubsystemTestOpMode extends LinearOpMode {
    
    @Override
    public void runOpMode() {
        TransferSubsystem transferSubsystem = new TransferSubsystem();
        
        if (!transferSubsystem.init(hardwareMap)) {
            telemetry.addData("ERROR", "Failed to initialize transfer!");
            telemetry.update();
            sleep(3000);
            return;
        }
        
        telemetry.addData("Transfer Test", "Ready!");
        telemetry.update();
        waitForStart();
        
        while (opModeIsActive()) {
            // Trigger controls for variable power
            double rightTrigger = gamepad1.right_trigger;
            double leftTrigger = gamepad1.left_trigger;
            double power = rightTrigger - leftTrigger;
            
            if (Math.abs(power) > 0.05) {
                transferSubsystem.setPower(power);
            }
            
            // Button controls
            if (gamepad1.a) {
                transferSubsystem.forward();
            }
            if (gamepad1.b) {
                transferSubsystem.reverse();
            }
            if (gamepad1.x) {
                transferSubsystem.stop();
            }
            
            // Telemetry
            telemetry.addData("Status", transferSubsystem.getStatus());
            telemetry.addData("Power", "%.2f", transferSubsystem.getPower());
            telemetry.addData("Running", transferSubsystem.isRunning());
            telemetry.update();
        }
        
        transferSubsystem.stop();
    }
}
