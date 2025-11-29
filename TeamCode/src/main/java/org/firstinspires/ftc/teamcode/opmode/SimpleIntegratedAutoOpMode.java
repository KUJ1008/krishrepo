package org.firstinspires.ftc.teamcode.opmode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.TrajectoryActionBuilder;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.BallisticCalculator;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.StatusSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TelemetrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.util.function.Supplier;

/**
 * Autonomous mode executing a single custom Road Runner path supplied by the user.
 */
@Autonomous(name = "🤖 SimpleIntegratedAutoOpMode", group = "Competition")
public class SimpleIntegratedAutoOpMode extends LinearOpMode {

    private static final double SHOOTER_ANGLE_DEG = 44.0;
    private static final double SHOOTER_POWER = 0.80;
    private static final long SHOOT_TIMEOUT_MS = 4000;
    private static final long SHOOT_RELEASE_MS = 250;

    private VisionSubsystem vision;
    private IntakeSubsystem intake;
    private TransferSubsystem transfer;
    private OuttakeSubsystem outtake;
    private StatusSubsystem status;
    private TelemetrySubsystem telemetryDisplay;
    private BallisticCalculator ballistics;

    private MecanumDrive drive;
    private FtcDashboard dashboard;
    private PathSpec selectedPath = PathSpec.PATH_ONE;

    @Override
    public void runOpMode() {
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        telemetryDisplay = new TelemetrySubsystem(telemetry, TelemetrySubsystem.TelemetryMode.DEBUG);

        telemetryDisplay.addData("Status", "Initializing subsystems...");
        telemetryDisplay.update();

        initializeSubsystems();

        telemetryDisplay.addData("Status", "Ready - waiting for START");
        telemetryDisplay.update();

        awaitStartSelection();

        waitForStart();

        if (!opModeIsActive()) {
            cleanup();
            return;
        }

        startDashboardStream();

        runAutonomousRoutine();

        reportFinalPose();
        cleanup();
    }

    private void initializeSubsystems() {

        drive = new MecanumDrive(hardwareMap, selectedPath.getStartPose());
        drive.localizer.setPose(selectedPath.getStartPose());

        vision = new VisionSubsystem();
        vision.init(hardwareMap);

        intake = new IntakeSubsystem();
        intake.init(hardwareMap);

        transfer = new TransferSubsystem();
        transfer.init(hardwareMap);

        outtake = new OuttakeSubsystem();
        outtake.init(hardwareMap);

        ballistics = new BallisticCalculator(
                outtake.getMinBallVelocityUncalibrated(),
                outtake.getMaxBallVelocityUncalibrated());

        status = new StatusSubsystem();
        status.init(hardwareMap);
        status.redAlliance();

        telemetryDisplay.addData("Vision", vision != null && vision.isInitialized() ? "✓" : "✗");
        telemetryDisplay.addData("Intake", intake != null && intake.isInitialized() ? "✓" : "✗");
        telemetryDisplay.addData("Transfer", transfer != null && transfer.isInitialized() ? "✓" : "✗");
        telemetryDisplay.addData("Outtake", outtake != null && outtake.isInitialized() ? "✓" : "✗");
        telemetryDisplay.addData("Ballistics", ballistics != null ? "✓" : "✗");
        telemetryDisplay.addData("Selected Path", selectedPath.getLabel());
        telemetryDisplay.update();
    }

    private void awaitStartSelection() {
        boolean prevLeft = false;
        boolean prevRight = false;

        while (!isStarted() && !isStopRequested()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if (left && !prevLeft) {
                selectedPath = selectedPath.previous();
                onPathSelectionChanged();
            } else if (right && !prevRight) {
                selectedPath = selectedPath.next();
                onPathSelectionChanged();
            }

            telemetryDisplay.clear();
            telemetryDisplay.addData("Status", "Ready - waiting for START");
            telemetryDisplay.addData("Selected Path", selectedPath.getLabel());
            telemetryDisplay.addData("Hint", "Use D-Pad ◀/▶ to change path");
            telemetryDisplay.update();

            prevLeft = left;
            prevRight = right;
            sleep(60);
        }
    }

    private void onPathSelectionChanged() {
        if (drive != null) {
            drive.localizer.setPose(selectedPath.getStartPose());
        }
    }

    private void runAutonomousRoutine() {
        String label = selectedPath.getLabel();
        logPhase("Trajectory", "Executing " + label);
        try {
            drive.updatePoseEstimate();
            Action action = selectedPath.buildTrajectory(drive, this::shootAction);
            Actions.runBlocking(action);
        } catch (RuntimeException e) {
            telemetryDisplay.addData("Trajectory Error", e.getMessage());
            telemetryDisplay.update();
        }
        logPhase("Trajectory", label + " complete");
    }

    private com.acmerobotics.roadrunner.Action shootAction() {
        return new ShootAction();
    }

    public enum Phase {
        INIT,
        RUNNING,
        RESET
    }

    private enum PathSpec {
        PATH_ONE("Path 1 (Left Field)", new Pose2d(-49.0, -49.0, Math.toRadians(234.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Supplier<Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathOneSequentialAction(drive, shooter);
            }
        },
        PATH_TWO("Path 2 (Right Field)", new Pose2d(56.0, -15.0, Math.toRadians(210.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Supplier<Action> shooter) {
                TrajectoryActionBuilder builder = drive.actionBuilder(drive.localizer.getPose());
                return builder
                        .strafeToLinearHeading(new Vector2d(35, -30), Math.toRadians(90))
                        .stopAndAdd(shooter.get())
                        .strafeTo(new Vector2d(35, -45))
                        .strafeToLinearHeading(new Vector2d(56, -15), Math.toRadians(210))
                        .strafeToLinearHeading(new Vector2d(56, -56), Math.toRadians(100))
                        .strafeTo(new Vector2d(60, -56))
                        .strafeToLinearHeading(new Vector2d(56, -15), Math.toRadians(210))
                        .stopAndAdd(shooter.get())
                        .build();
            }
        };

        private final String label;
        private final Pose2d startPose;

        PathSpec(String label, Pose2d startPose) {
            this.label = label;
            this.startPose = startPose;
        }

        String getLabel() {
            return label;
        }

        Pose2d getStartPose() {
            return startPose;
        }

        PathSpec next() {
            PathSpec[] values = values();
            return values[(ordinal() + 1) % values.length];
        }

        PathSpec previous() {
            PathSpec[] values = values();
            return values[(ordinal() - 1 + values.length) % values.length];
        }

        abstract com.acmerobotics.roadrunner.Action buildTrajectory(
                MecanumDrive drive,
                Supplier<Action> shooter);
    }

    private static class PathOneSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Supplier<Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathOneSequentialAction(MecanumDrive drive, Supplier<Action> shooter) {
            this.drive = drive;
            this.shooter = shooter;
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.5;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.5;

        }
        
        @Override
        public boolean run(@NonNull com.acmerobotics.dashboard.telemetry.TelemetryPacket packet) {
            if (currentSegment == null) {
                // Check if all segments are complete
                if (segmentIndex >= 3) {
                    return false;
                }
                
                // Initialize or move to next segment
                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();


                switch (segmentIndex) {
                    case 0:
                        // First segment - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .setReversed(false)
                                .strafeTo(new Vector2d(-30, -30))
                                .stopAndAdd(shooter.get())
                                .setReversed(true)
                                .strafeToLinearHeading(new Vector2d(-12, -30), Math.toRadians(90))
                                .build();
                        break;
                    case 1:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel, slowMaxAccel)
                                .strafeTo(new Vector2d(-12, -45))
                                .build();
                        break;
                    case 2:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .setReversed(false)
                                .strafeToLinearHeading(new Vector2d(-30, -30), Math.toRadians(234))
                                .stopAndAdd(shooter.get())
                                .setReversed(true)
                                .strafeToLinearHeading(new Vector2d(12, -30), Math.toRadians(90))
                                .strafeTo(new Vector2d(12, -45))
                                .setReversed(false)
                                .strafeToLinearHeading(new Vector2d(-30, -30), Math.toRadians(234))
                                .stopAndAdd(shooter.get())
                                .build();
                        break;
                }
            }
            
            // Run current segment
            boolean segmentRunning = currentSegment.run(packet);
            
            if (!segmentRunning) {
                // Segment completed, move to next
                currentSegment = null;
                segmentIndex++;
                // Check if we've completed all segments
                if (segmentIndex >= 3) {
                    return false;
                }
            }
            
            return true; // Continue running
        }
    }

    private class ShootAction implements com.acmerobotics.roadrunner.Action {
        private static final int SHOTS_PER_ACTION = 3;
        private Phase phase = Phase.INIT;
        private long startTime;
        private long resetStartTime;
        private boolean hasFired;
        private boolean hasCompletedCycle;
        private long cycleCompleteTime;
        private double requestedVelocity = 0.0;
        private double requestedAngle = SHOOTER_ANGLE_DEG;
        private boolean usingBallistics = false;
        private int shotCount = 0;

        @Override
        public boolean run(@NonNull com.acmerobotics.dashboard.telemetry.TelemetryPacket packet) {
            switch (phase) {
                case INIT:
                    if (outtake == null) {
                        return false;
                    }

                    requestedAngle = SHOOTER_ANGLE_DEG;
                    requestedVelocity = fallbackVelocity();
                    usingBallistics = computeBallisticSolution();

                    outtake.setAngle(requestedAngle);
                    if (transfer != null) {
                        transfer.forward();
                    }
                    startTime = System.currentTimeMillis();
                    hasFired = false;
                    hasCompletedCycle = false;
                    cycleCompleteTime = 0;
                    phase = Phase.RUNNING;
                    break;

                case RUNNING:
                    outtake.updateFiring(true, requestedVelocity);
                    if (outtake.isFiring()) {
                        hasFired = true;
                    }

                    // Check if pusher has completed a full cycle (reached WAITING_AT_REST state)
                    // This indicates the ball has been pushed and the pusher is returning
                    String pusherState = outtake.getPusherState();
                    if (hasFired && "WAITING_AT_REST".equals(pusherState) && !hasCompletedCycle) {
                        hasCompletedCycle = true;
                        cycleCompleteTime = System.currentTimeMillis();
                    }

                    boolean timedOut = System.currentTimeMillis() - startTime >= SHOOT_TIMEOUT_MS;
                    // Wait for cycle to complete AND pusher to return to IDLE, or timeout
                    // Add extra time after cycle completion to ensure ball is fully released
                    boolean cycleCompleteAndIdle = hasCompletedCycle && 
                        !outtake.isFiring() && 
                        (System.currentTimeMillis() - cycleCompleteTime >= SHOOT_RELEASE_MS);
                    
                    if (cycleCompleteAndIdle || timedOut) {
                        resetStartTime = System.currentTimeMillis();
                        phase = Phase.RESET;
                    }
                    break;

                case RESET:
                    if (transfer != null) {
                        transfer.stop();
                    }
                    if (System.currentTimeMillis() - resetStartTime >= SHOOT_RELEASE_MS) {
                        outtake.stop();
                        if (status != null) {
                            status.readyToFire();
                        }
                        shotCount++;
                        // If we've completed all shots, finish the action
                        if (shotCount >= SHOTS_PER_ACTION) {
                            outtake.updateFiring(false, 0.0);
                            return false;
                        }
                        // Otherwise, prepare for the next shot
                        phase = Phase.INIT;
                    }
                    break;
            }

            packet.put("ShooterPhase", phase.name());
            packet.put("TargetAngle", requestedAngle);
            packet.put("TargetVelocity", requestedVelocity);
            packet.put("BallisticsUsed", usingBallistics);
            packet.put("ShotCount", String.format("%d/%d", shotCount + (phase == Phase.RUNNING || phase == Phase.RESET ? 1 : 0), SHOTS_PER_ACTION));
            return true;
        }

        private double fallbackVelocity() {
            return outtake.rpmToBallVelocity(outtake.PARAMS.MOTOR_MAX_RPM * SHOOTER_POWER);
        }

        private boolean computeBallisticSolution() {
            if (vision == null || ballistics == null) {
                return false;
            }

            vision.update();

            if (!vision.hasTarget()) {
                return false;
            }

            boolean solvable = ballistics.calculate(vision.getTargetX(), vision.getTargetY());
            if (!solvable) {
                return false;
            }

            double angle = Range.clip(
                    ballistics.getCalculatedAngle(),
                    outtake.getMinLaunchAngleDegrees(),
                    outtake.getMaxLaunchAngleDegrees());

            double velocity = Range.clip(
                    ballistics.getRequiredVelocity(),
                    outtake.getMinBallVelocityUncalibrated(),
                    outtake.getMaxBallVelocityUncalibrated());

            requestedAngle = angle;
            requestedVelocity = velocity;
            return true;
        }
    }

    private void startDashboardStream() {
        if (vision != null && vision.isInitialized()) {
            try {
                dashboard.startCameraStream(vision.getVisionPortal(), 0);
            } catch (Exception ignored) {
            }
        }
    }

    private void logPhase(String phase, String detail) {
        telemetryDisplay.clear();
        telemetryDisplay.addData("Phase", phase);
        telemetryDisplay.addData("Detail", detail);
        telemetryDisplay.update();
    }

    private void reportFinalPose() {
        Pose2d pose = drive.localizer.getPose();

        telemetryDisplay.addData("Final Pose", String.format("x=%.1f, y=%.1f, θ=%.1f°",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble())));
        telemetryDisplay.update();
    }

    private void cleanup() {
        if (intake != null) {
            intake.stop();
        }
        if (transfer != null) {
            transfer.stop();
        }
        if (outtake != null) {
            outtake.stop();
        }
        if (status != null) {
            status.off();
        }
        if (vision != null) {
            vision.close();
        }
        if (dashboard != null) {
            dashboard.stopCameraStream();
        }

        telemetryDisplay.addData("Status", "Autonomous complete");
        telemetryDisplay.update();
    }
}