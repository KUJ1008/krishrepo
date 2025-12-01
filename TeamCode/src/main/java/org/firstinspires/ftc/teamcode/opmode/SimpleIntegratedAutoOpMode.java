package org.firstinspires.ftc.teamcode.opmode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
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
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.function.Supplier;

/**
 * Autonomous mode executing a single custom Road Runner path supplied by the user.
 */
@Autonomous(name = "🤖 SimpleIntegratedAutoOpMode", group = "Competition")
public class SimpleIntegratedAutoOpMode extends LinearOpMode {

    private static final double SHOOTER_ANGLE_DEG = 44.0;
    private static final double SHOOTER_POWER = 0.80;
    private static final long SHOOT_TIMEOUT_MS = 7000;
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
    private boolean isRedAlliance = true; // Start with red alliance

    private boolean prevStart = false;

    // AprilTag ID configuration for red and blue alliances
    // Typical FTC games use tags 1-3 for red and 4-6 for blue
    // Adjust these values based on your specific game's AprilTag layout
    private static final int RED_TAG_ID = 24;  // Red alliance tag ID (or -1 for any red tag)
    private static final int BLUE_TAG_ID = 20; // Blue alliance tag ID (or -1 for any blue tag)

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

        // Ensure camera configuration completes before starting autonomous
        // This is important because configureCamera() is only called in update(),
        // which may not have been called enough times if start was pressed quickly
        ensureCameraConfigured();

        waitForStart();

        if (!opModeIsActive()) {
            cleanup();
            return;
        }

        startDashboardStream();

        intake.start();

        transfer.forward();

        runAutonomousRoutine();

        intake.stop();

        transfer.stop();

        reportFinalPose();
        cleanup();
    }

    private void handleControl() {
        boolean currentStart = gamepad1.options;

        // Toggle between red and blue alliance AprilTag IDs with Start button
        if (currentStart && !prevStart) {
            isRedAlliance = !isRedAlliance;
            if (vision != null) {
                int newTagId = isRedAlliance ? RED_TAG_ID : BLUE_TAG_ID;
                vision.setDesiredTagId(newTagId);
                telemetry.addData("AprilTag Alliance", isRedAlliance ? "RED (Tag " + RED_TAG_ID + ")" : "BLUE (Tag " + BLUE_TAG_ID + ")");
                telemetry.update();
            }
            if (status != null) {
                if (isRedAlliance) {
                    status.redAlliance();
                } else {
                    status.blueAlliance();
                }
            }
        }
        prevStart = currentStart;
    }

    private void initializeSubsystems() {

        drive = new MecanumDrive(hardwareMap, selectedPath.getStartPose());
        drive.localizer.setPose(selectedPath.getStartPose());

        // Configure Vision - start with red alliance
        vision = new VisionSubsystem();
        vision.setDesiredTagId(isRedAlliance ? RED_TAG_ID : BLUE_TAG_ID);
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
        if (status != null) {
            if (isRedAlliance) {
                status.redAlliance();
            } else {
                status.blueAlliance();
            }
        }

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

            handleControl();

            // Update vision to detect tags - use full method signature like TeleOp mode
            // This ensures proper camera configuration and temporal filtering
            if (vision != null && vision.isInitialized()) {
                vision.update(false, false, intake, transfer);
            }

            telemetryDisplay.clear();
            telemetryDisplay.addData("Status", "Ready - waiting for START");
            telemetryDisplay.addData("Selected Path", selectedPath.getLabel());
            telemetryDisplay.addData("Alliance", isRedAlliance ? "RED" : "BLUE");
            int desiredTagId = isRedAlliance ? RED_TAG_ID : BLUE_TAG_ID;
            telemetryDisplay.addData("Desired Tag ID", "%d", desiredTagId);
            
            // Show detected tags with debugging information
            if (vision != null && vision.isInitialized()) {
                java.util.List<AprilTagDetection> detections = vision.getAllDetections();
                telemetryDisplay.addData("Tags Detected", "%d", detections.size());
                if (detections.size() > 0) {
                    StringBuilder tagIds = new StringBuilder();
                    for (int i = 0; i < detections.size(); i++) {
                        if (i > 0) tagIds.append(", ");
                        tagIds.append(detections.get(i).id);
                    }
                    
                    telemetryDisplay.addData("Detected Tag IDs", tagIds.toString());
                }
                telemetryDisplay.addData("Desired Tag ID (Vision)", "%d", vision.getDesiredTagId());
                telemetryDisplay.addData("Has Target", vision.hasTarget() ? "YES" : "NO");
                if (vision.hasTarget()) {
                    telemetryDisplay.addData("Target ID", "%d", vision.getTargetId());
                    telemetryDisplay.addData("Target Range", "%.1f in", vision.getTargetRange());
                    telemetryDisplay.addData("Target Bearing", "%.1f°", vision.getTargetBearing());
                    telemetryDisplay.addData("Target X", "%.1f in", vision.getTargetX());
                    telemetryDisplay.addData("Target Y", "%.1f in", vision.getTargetY());
                }
                
                // Debugging information
                telemetryDisplay.addData("--- Vision Debug ---", "");
                telemetryDisplay.addData("Camera State", vision.getCameraState());
                telemetryDisplay.addData("Camera Config", vision.getCameraConfigState());
                telemetryDisplay.addData("Camera Configured", vision.isCameraConfigured() ? "YES" : "NO");
                telemetryDisplay.addData("Servos Paused", vision.areServosPaused() ? "YES" : "NO");
                telemetryDisplay.addData("Stable Detections", "%d", vision.getStableDetectionCount());
                telemetryDisplay.addData("History Count", "%d/%d", vision.getDetectionHistoryCount(), 
                    VisionSubsystem.PARAMS.STABILITY_FRAMES_REQUIRED);
            }
            
            telemetryDisplay.addData("Hint", "Use D-Pad ◀/▶ to change path");
            telemetryDisplay.addData("Hint2", "Use Options to toggle alliance");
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

    /**
     * Ensure camera configuration completes before starting autonomous.
     * This is necessary because configureCamera() is only called in update(),
     * which may not have been called enough times if start was pressed quickly.
     */
    private void ensureCameraConfigured() {
        if (vision == null || !vision.isInitialized()) {
            return;
        }

        long startTime = System.currentTimeMillis();
        long timeoutMs = 5000; // 5 second timeout

        while (!vision.isCameraConfigured() && (System.currentTimeMillis() - startTime < timeoutMs)) {
            // Call update to progress camera configuration state machine
            vision.update(false, false, intake, transfer);
            
            telemetryDisplay.addData("Status", "Configuring camera...");
            telemetryDisplay.addData("Camera State", vision.getCameraState());
            telemetryDisplay.addData("Camera Config", vision.getCameraConfigState());
            telemetryDisplay.update();
            
            try {
                Thread.sleep(50); // Small delay to allow camera config to progress
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                break;
            }
        }

        if (vision.isCameraConfigured()) {
            telemetryDisplay.addData("Status", "Camera configured ✓");
        } else {
            telemetryDisplay.addData("Status", "Camera config timeout ⚠");
        }
        telemetryDisplay.update();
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

    private Action shootAction() {
        return new ShootAction();
    }

    public enum Phase {
        INIT,
        RUNNING,
        RESET
    }

    private enum PathSpec {
        PATH_ONE("Path 1 Blue", new Pose2d(-49.0, -49.0, Math.toRadians(234.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Supplier<Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathOneSequentialAction(drive, shooter);
            }
        },
        PATH_TWO("Path 2 Blue", new Pose2d(55.0, 0.0, Math.toRadians(180.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Supplier<Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathTwoSequentialAction(drive, shooter);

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

        abstract Action buildTrajectory(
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
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.1;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.1;

        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (currentSegment == null) {
                // Check if all segments are complete
                if (segmentIndex >= 5) {
                    return false;
                }

                // Initialize or move to next segment
                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();


                switch (segmentIndex) {
                    case 0:
                        // First segment - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeTo(new Vector2d(-20, -20))
                                .stopAndAdd(shooter.get())

                                .strafeToLinearHeading(new Vector2d(-8, -30), Math.toRadians(102))
                                .build();
                        break;
                    case 1:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel, slowMaxAccel)
                                .strafeTo(new Vector2d(-8, -36.5))
                                .build();
                        break;
                    case 2:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(new Vector2d(-20, -17), Math.toRadians(225))
                                .stopAndAdd(shooter.get())

                                .strafeToLinearHeading(new Vector2d(14.5, -16), Math.toRadians(93))
                                .build();
                        break;
                    case 3:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel, slowMaxAccel)
                                .strafeTo(new Vector2d(14.5, -36))
                                .build();
                        break;
                    case 4:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(new Vector2d(-20, -17), Math.toRadians(225))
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
                if (segmentIndex >= 5) {
                    return false;
                }
            }

            return true; // Continue running
        }
    }
    private static class PathTwoSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Supplier<Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathTwoSequentialAction(MecanumDrive drive, Supplier<Action> shooter) {
            this.drive = drive;
            this.shooter = shooter;
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.1;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.1;

        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {

            if (currentSegment == null) {

                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();

                switch (segmentIndex) {

                    case 0:
                        currentSegment = drive.actionBuilder(currentPose)
                                .turnTo(Math.toRadians(203))
                                .stopAndAdd(shooter.get())
                                .strafeToLinearHeading(new Vector2d(30, -30), Math.toRadians(90))
                                .build();
                        break;

                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel, slowMaxAccel)
                                .strafeTo(new Vector2d(30, -53))
                                .build();
                        break;

                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(new Vector2d(45, 0), Math.toRadians(203))
                                .stopAndAdd(shooter.get())
                                .strafeToLinearHeading(new Vector2d(35, -60), Math.toRadians(180))
                                .build();
                        break;

                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel, slowMaxAccel)
                                .strafeTo(new Vector2d(35, -60))
                                .build();
                        break;

                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(new Vector2d(30, 0), Math.toRadians(203))
                                .stopAndAdd(shooter.get())
                                .build();
                        break;
                    default:
                        return false;
                }
            }

            boolean running = currentSegment.run(packet);

            if (!running) {
                currentSegment = null;
                segmentIndex++;
            }

            return true;
        }
    }


    private class ShootAction implements Action {
        private static final int TARGET_CYCLES = 3;
        
        private Phase phase = Phase.INIT;
        private long startTime;
        private long resetStartTime;
        private boolean hasFired;
        private long cycleCompleteTime;
        private int completedCycles = 0;
        private String previousPusherState = "";
        private double requestedVelocity = 0.0;
        private double requestedAngle = SHOOTER_ANGLE_DEG;
        private boolean usingBallistics = false;
        private String ballisticStatus = "";
        private int ballisticDetectionAttempts = 0;

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            switch (phase) {
                case INIT:
                    if (outtake == null) {
                        return false;
                    }

                    requestedAngle = SHOOTER_ANGLE_DEG;
                    requestedVelocity = fallbackVelocity();
                    usingBallistics = computeBallisticSolution();

                    outtake.setAngle(requestedAngle);
                    startTime = System.currentTimeMillis();
                    hasFired = false;
                    cycleCompleteTime = 0;
                    completedCycles = 0;
                    previousPusherState = "";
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
                    // Detect cycle completion: transition TO WAITING_AT_REST FROM another state after firing
                    boolean transitionedToRest = hasFired && 
                            "WAITING_AT_REST".equals(pusherState) && 
                            !"WAITING_AT_REST".equals(previousPusherState);
                    
                    if (transitionedToRest) {
                        completedCycles++;
                        cycleCompleteTime = System.currentTimeMillis();
                    }
                    
                    // Update previous state for next iteration
                    previousPusherState = pusherState;

                    boolean timedOut = System.currentTimeMillis() - startTime >= SHOOT_TIMEOUT_MS;
                    // Move to reset when 3 cycles complete or timeout reached
                    boolean reachedTargetCycles = completedCycles >= TARGET_CYCLES;
                    if (reachedTargetCycles || timedOut) {
                        resetStartTime = System.currentTimeMillis();
                        phase = Phase.RESET;
                    }
                    break;

                case RESET:
                    outtake.updateFiring(false, 0.0);
                    if (System.currentTimeMillis() - resetStartTime >= SHOOT_RELEASE_MS) {
                        outtake.stop();
                        if (status != null) {
                            status.readyToFire();
                        }
                        return false;
                    }
                    break;
            }

            packet.put("ShooterPhase", phase.name());
            packet.put("TargetAngle", requestedAngle);
            packet.put("TargetVelocity", requestedVelocity);
            packet.put("BallisticsUsed", usingBallistics);
            packet.put("BallisticsStatus", ballisticStatus);
            packet.put("BallisticsAttempts", ballisticDetectionAttempts);
            packet.put("CompletedCycles", String.format("%d/%d", completedCycles, TARGET_CYCLES));
            
            // Add comprehensive vision debugging information
            if (vision != null && vision.isInitialized()) {
                java.util.List<AprilTagDetection> detections = vision.getAllDetections();
                packet.put("TagsDetected", detections.size());
                packet.put("DesiredTagId", vision.getDesiredTagId());
                packet.put("HasTarget", vision.hasTarget());
                packet.put("CameraState", vision.getCameraState());
                packet.put("CameraConfig", vision.getCameraConfigState());
                packet.put("CameraConfigured", vision.isCameraConfigured());
                packet.put("ServosPaused", vision.areServosPaused());
                packet.put("StableDetections", vision.getStableDetectionCount());
                packet.put("HistoryCount", String.format("%d/%d", vision.getDetectionHistoryCount(), 
                    VisionSubsystem.PARAMS.STABILITY_FRAMES_REQUIRED));
                
                if (vision.hasTarget()) {
                    packet.put("TargetTagId", vision.getTargetId());
                    packet.put("TargetRange", String.format("%.1f", vision.getTargetRange()));
                    packet.put("TargetBearing", String.format("%.1f", vision.getTargetBearing()));
                    packet.put("TargetX", String.format("%.1f", vision.getTargetX()));
                    packet.put("TargetY", String.format("%.1f", vision.getTargetY()));
                }
                
                if (detections.size() > 0) {
                    StringBuilder tagIds = new StringBuilder();
                    for (int i = 0; i < detections.size(); i++) {
                        if (i > 0) tagIds.append(", ");
                        tagIds.append(detections.get(i).id);
                    }
                    packet.put("DetectedTagIds", tagIds.toString());
                }
            } else {
                packet.put("VisionStatus", vision == null ? "NULL" : "NOT_INITIALIZED");
            }
            
            return true;
        }

        private double fallbackVelocity() {
            return outtake.rpmToBallVelocity(outtake.PARAMS.MOTOR_MAX_RPM * SHOOTER_POWER);
        }

        private boolean computeBallisticSolution() {
            if (vision == null || ballistics == null) {
                ballisticStatus = "Error: Vision or ballistics null";
                return false;
            }

            // Use the shooting-aware update method that pauses servos for clean detection
            // This gives the vision system better conditions to detect the target
            // Temporal filtering requires STABILITY_FRAMES_REQUIRED (5) frames for stable detection
            // We need to give it enough update cycles to build up the detection history
            
            ballisticStatus = "Starting detection...";
            ballisticDetectionAttempts = 0;
            
            // First, ensure camera configuration is complete by doing a few updates
            // Camera config happens asynchronously in update(), so we need to call it multiple times
            for (int i = 0; i < 3; i++) {
                vision.update(false, true, intake, transfer);
                try {
                    Thread.sleep(50); // Give camera config time to progress
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                    break;
                }
            }
            
            // Now perform detection updates - need at least 5-6 frames for temporal filtering
            // The temporal filter requires STABILITY_FRAMES_REQUIRED (5) consistent frames
            for (int i = 0; i < 8; i++) {
                ballisticDetectionAttempts++;
                vision.update(false, true, intake, transfer);
                
                boolean hasTarget = vision.hasTarget();
                
                if (hasTarget) {
                    // Found target, but continue a bit more to ensure it's stable
                    // Temporal filter needs multiple consecutive stable frames
                    try {
                        Thread.sleep(30); // Small delay between updates for stable detection
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        break;
                    }
                    // Check again after a few more frames to ensure stability
                    if (i >= 5 && vision.hasTarget()) {
                        ballisticStatus = "Stable target found";
                        break; // Stable target found
                    }
                } else {
                    try {
                        Thread.sleep(30); // Small delay between updates
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                        break;
                    }
                }
            }

            if (!vision.hasTarget()) {
                ballisticStatus = String.format("No target after %d attempts", ballisticDetectionAttempts);
                return false;
            }

            boolean solvable = ballistics.calculate(vision.getTargetX(), vision.getTargetY());
            if (!solvable) {
                ballisticStatus = String.format("Cannot solve: X=%.1f, Y=%.1f", 
                    vision.getTargetX(), vision.getTargetY());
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
            
            ballisticStatus = String.format("Success: %.1f° @ %.1f in/s", angle, velocity);
            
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