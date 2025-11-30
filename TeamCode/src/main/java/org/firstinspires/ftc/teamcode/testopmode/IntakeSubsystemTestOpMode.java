package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/**
 * IntakeSubsystemTestOpMode - Simple test for IntakeSubsystem
 * 
 * Controls:
 * - Right Trigger: Intake forward
 * - Left Trigger: Intake reverse  
 * - A Button: Start intake
 * - B Button: Reverse intake
 * - X Button: Stop intake
 */
@TeleOp(name="Intake Test", group = "Test")
@Disabled
public class IntakeSubsystemTestOpMode extends LinearOpMode {
    
    @Override
    public void runOpMode() {
        IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
        
        if (!intakeSubsystem.init(hardwareMap)) {
            telemetry.addData("ERROR", "Failed to initialize intake!");
            telemetry.update();
            sleep(3000);
            return;
        }
        
        telemetry.addData("Intake Test", "Ready!");
        telemetry.update();
        waitForStart();
        
        while (opModeIsActive()) {
            // Trigger controls
            double rightTrigger = gamepad1.right_trigger;
            double leftTrigger = gamepad1.left_trigger;
            double power = rightTrigger - leftTrigger;
            
            if (Math.abs(power) > 0.05) {
                intakeSubsystem.setPower(power);
            }
            
            // Button controls
            if (gamepad1.a) {
                intakeSubsystem.start();
            }
            if (gamepad1.b) {
                intakeSubsystem.reverse();
            }
            if (gamepad1.x) {
                intakeSubsystem.stop();
            }
            
            // Telemetry
            telemetry.addData("Status", intakeSubsystem.getStatus());
            telemetry.addData("Power", "%.2f", intakeSubsystem.getPower());
            telemetry.addData("Running", intakeSubsystem.isRunning());
            telemetry.update();
        }
        
        intakeSubsystem.stop();
    }
}
