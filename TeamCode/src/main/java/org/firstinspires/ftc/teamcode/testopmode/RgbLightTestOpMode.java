package org.firstinspires.ftc.teamcode.testopmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.StatusSubsystem;

/**
 * Simple diagnostic OpMode that lets the driver sweep the RGB light servo
 * position across its full 0.0 - 1.0 range using the D-Pad. The current value
 * is displayed on telemetry so different colors can be mapped to positions.
 *
 * Controls:
 * - D-Pad Up:    Increase position by STEP
 * - D-Pad Down:  Decrease position by STEP
 * - A Button:    Reset position to 0.0
 * - B Button:    Jump to 1.0
 * - X Button:    Jump to midpoint (0.5)
 */
@TeleOp(name = "RGB Light Test", group = "Diagnostics")
public class RgbLightTestOpMode extends LinearOpMode {

    private static final double STEP = 0.02;

    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        StatusSubsystem status = new StatusSubsystem();
        boolean initialized = status.init(hardwareMap);

        double targetPosition = initialized ? status.getPosition() : 0.0;

        telemetry.addLine("RGB Light Diagnostic");
        telemetry.addLine("Use dpad up/down to change the servo position.");
        telemetry.addLine("A=0.0, X=0.5, B=1.0");
        telemetry.addData("Hardware", initialized ? "rgbLight detected" : "FAILED to initialize rgbLight");
        telemetry.update();

        waitForStart();

        boolean prevDpadUp = false;
        boolean prevDpadDown = false;
        boolean prevA = false;
        boolean prevB = false;
        boolean prevX = false;

        while (opModeIsActive()) {
            boolean dpadUp = gamepad1.dpad_up;
            boolean dpadDown = gamepad1.dpad_down;
            boolean buttonA = gamepad1.a;
            boolean buttonB = gamepad1.b;
            boolean buttonX = gamepad1.x;

            if (dpadUp && !prevDpadUp) {
                targetPosition = Range.clip(targetPosition + STEP, 0.0, 1.0);
            } else if (dpadDown && !prevDpadDown) {
                targetPosition = Range.clip(targetPosition - STEP, 0.0, 1.0);
            }

            if (buttonA && !prevA) {
                targetPosition = 0.0;
            }

            if (buttonX && !prevX) {
                targetPosition = 0.5;
            }

            if (buttonB && !prevB) {
                targetPosition = 1.0;
            }

            prevDpadUp = dpadUp;
            prevDpadDown = dpadDown;
            prevA = buttonA;
            prevB = buttonB;
            prevX = buttonX;

            if (initialized) {
                status.setPosition(targetPosition);
            }

            telemetry.addData("Initialized", initialized);
            telemetry.addData("Target Position", "%.3f", targetPosition);
            telemetry.addData("Servo Position", "%.3f", status.getPosition());
            telemetry.addData("Step", STEP);
            telemetry.addData("Loop Time (ms)", "%.1f", loopTimer.milliseconds());
            telemetry.update();

            loopTimer.reset();
            idle();
        }

        if (initialized) {
            status.off();
        }
    }
}

