package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;

/**
 * OuttakeSubsystemTestOpMode - Simple test for OuttakeSubsystem
 * 
 * Control Scheme:
 * - Right Trigger: Variable launcher velocity (0.0 to max)
 * - A Button: Start/stop firing sequence
 * - D-Pad Up/Down: Adjust launch angle
 * - D-Pad Left/Right: Set angle to min/max
 */
@TeleOp(name="Outtake Subsystem Test", group = "Test")
@Disabled
public class OuttakeSubsystemTestOpMode extends LinearOpMode {
    
    private OuttakeSubsystem outtakeSubsystem = null;
    private boolean isFiring = false;
    
    @Override
    public void runOpMode() {
        outtakeSubsystem = new OuttakeSubsystem();
        
        telemetry.addData("Status", "Initializing...");
        telemetry.update();
        
        if (!outtakeSubsystem.init(hardwareMap)) {
            telemetry.addData("ERROR", "Failed to initialize!");
            telemetry.update();
            sleep(3000);
            return;
        }
        
        outtakeSubsystem.setAngle(45.0);
        telemetry.addData("Status", "Ready!");
        telemetry.update();
        
        waitForStart();
        
        while (opModeIsActive()) {
            handleControls();
            updateFiringState();
            updateTelemetry();
            sleep(20);
        }
        
        outtakeSubsystem.stop();
    }
    
    private void handleControls() {
        // A Button: Toggle firing
        if (gamepad1.a) {
            isFiring = !isFiring;
        }
        
        // Right Trigger: Variable velocity (convert to ball velocity)
        if (gamepad1.right_trigger > 0.05) {
            double targetRPM = gamepad1.right_trigger * outtakeSubsystem.PARAMS.MOTOR_MAX_RPM;
            double targetVelocity = outtakeSubsystem.rpmToBallVelocity(targetRPM);
            outtakeSubsystem.setVelocity(targetVelocity);
        }
        
        // D-Pad: Angle control
        if (gamepad1.dpad_up) {
            outtakeSubsystem.setAngle(outtakeSubsystem.getAngle() + 5.0);
        }
        if (gamepad1.dpad_down) {
            outtakeSubsystem.setAngle(outtakeSubsystem.getAngle() - 5.0);
        }
        if (gamepad1.dpad_left) {
            outtakeSubsystem.setAngle(outtakeSubsystem.getMinLaunchAngleDegrees());
        }
        if (gamepad1.dpad_right) {
            outtakeSubsystem.setAngle(outtakeSubsystem.getMaxLaunchAngleDegrees());
        }
    }
    
    private void updateFiringState() {
        if (isFiring) {
            // Convert trigger input to velocity
            double targetRPM = Math.max(gamepad1.right_trigger, 0.1) * outtakeSubsystem.PARAMS.MOTOR_MAX_RPM;
            double targetVelocity = outtakeSubsystem.rpmToBallVelocity(targetRPM);
            outtakeSubsystem.updateFiring(true, targetVelocity, null);
        } else {
            outtakeSubsystem.updateFiring(false, 0.0, null);
        }
    }
    
    private void updateTelemetry() {
        telemetry.clear();
        telemetry.addData("Firing", isFiring ? "YES" : "NO");
        telemetry.addData("Current Velocity", "%.1f in/s", outtakeSubsystem.getCurrentBallVelocity());
        telemetry.addData("Angle", "%.1f°", outtakeSubsystem.getAngle());
        telemetry.addData("Left RPM", "%.1f", outtakeSubsystem.getLeftRPM());
        telemetry.addData("Right RPM", "%.1f", outtakeSubsystem.getRightRPM());
        telemetry.addData("Ball Velocity", "%.1f in/s", outtakeSubsystem.getCurrentBallVelocity());
        telemetry.addData("Pusher State", outtakeSubsystem.getPusherState());
        telemetry.update();
    }
}
