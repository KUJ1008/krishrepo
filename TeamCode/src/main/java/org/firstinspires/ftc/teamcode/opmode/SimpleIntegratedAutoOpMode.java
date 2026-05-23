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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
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

import java.util.function.Function;

/**
 * Autonomous mode executing a single custom Road Runner path supplied by the
 * user.
 */
@Autonomous(name = "🤖 SimpleIntegratedAutoOpMode", group = "Competition")
public class SimpleIntegratedAutoOpMode extends LinearOpMode {

    private static final double SHOOTER_ANGLE_DEG = 48.0;
    // Long ZONE
    // private static final double SHOOTER_POWER = 0.575;
    // Short ZONE
    private static final double SHOOTER_POWER = 0.44;
    private static final long SHOOT_TIMEOUT_MS = 3400;
    private static final long SHOOT_RELEASE_MS = 370;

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
    private static final int RED_TAG_ID = 24; // Red alliance tag ID (or -1 for any red tag)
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
                telemetry.addData("AprilTag Alliance",
                        isRedAlliance ? "RED (Tag " + RED_TAG_ID + ")" : "BLUE (Tag " + BLUE_TAG_ID + ")");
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
        outtake.setVisionSubsystem(vision);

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
                        if (i > 0)
                            tagIds.append(", ");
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

    /**
     * Returns a shoot action with the given timeout. Use -1 or any non-positive
     * value for the default timeout.
     */
    private Action shootAction(long timeoutMs) {
        return new ShootAction(timeoutMs <= 0 ? SHOOT_TIMEOUT_MS : timeoutMs);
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
                    MecanumDrive drive, Function<Long, Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathOneSequentialAction(drive, shooter);
            }
        },
        PATH_TWO("Path 2 Blue", new Pose2d(55.0, 0.0, Math.toRadians(180.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathTwoSequentialAction(drive, shooter);

            }
        },
        PATH_THREE("Path 1 Red", new Pose2d(-49.0, 49.0, Math.toRadians(145.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathThreeSequentialAction(drive, shooter);

            }
        },
        PATH_FOUR("Path 2 Red", new Pose2d(55.0, 0.0, Math.toRadians(180.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathFourSequentialAction(drive, shooter);

            }
        },
        PATH_FIVE("Path 3 Blue", new Pose2d(-49.0, -49.0, Math.toRadians(234.0))) {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                // Return a custom action that sequences the segments with proper pose updates
                return new PathFiveSequentialAction(drive, shooter);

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
                Function<Long, Action> shooter);
    }

    private static class PathOneSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Function<Long, Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathOneSequentialAction(MecanumDrive drive, Function<Long, Action> shooter) {
            this.drive = drive;
            this.shooter = shooter;
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.1;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.1;

        }

        // The axis of the field works like, the x and y cartigian plane is facing the
        // red goal post
        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (currentSegment == null) {
                // Check if all segments are complete
                if (segmentIndex >= 7) {
                    return false;
                }

                // Initialize or move to next segment
                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();

                switch (segmentIndex) {
                    case 0:
                        // First segment - normal speed
                        currentSegment = drive.actionBuilder(currentPose)

                                .afterDisp(25, shooter.apply((long) 2700))// This is telling the
                                // robot to shoot after 5
                                // inches(if
                                // shoots too early increase)

                                .strafeToLinearHeading(new Vector2d(-21, -30), Math.toRadians(231))// counterClockwise
                                //
                                .waitSeconds(1.7)
                                // .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))

                                .strafeToLinearHeading(new Vector2d(-10.5, -36), Math.toRadians(123)) // make sure x is
                                // the same as next
                                // strafe
                                .build();
                        break;
                    case 1:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel + 5)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(-10.5, -38))
                                .strafeTo(new Vector2d(-10.5, -39))
                                .strafeTo(new Vector2d(-10.5, -42))
                                .build();
                        break;
                    case 2:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(22, shooter.apply((long) 3800))
                                .strafeToLinearHeading(new Vector2d(-20, -16), Math.toRadians(222))
                                .waitSeconds(1.7)

                                .strafeToLinearHeading(new Vector2d(13, -26), Math.toRadians(112))
                                .build();
                        break;
                    case 3:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(13, -38))
                                .strafeTo(new Vector2d(13, -39))
                                .strafeTo(new Vector2d(13, -41))
                                .build();
                        break;
                    case 4:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(37, shooter.apply((long) 3400))
                                .strafeToLinearHeading(new Vector2d(-24, -20), Math.toRadians(224))
                                .waitSeconds(1.7)
                                // .strafeTo(new Vector2d(0, -25))
                                .strafeToLinearHeading(new Vector2d(30, -22), Math.toRadians(112))
                                .build();
                        break;
                    case 5:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 11, slowMaxAccel)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(30, -38))
                                .strafeTo(new Vector2d(30, -39))
                                .strafeTo(new Vector2d(30, -41))
                                .build();
                        break;
                    case 6:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(50, shooter.apply((long) 4500))
                                .strafeToLinearHeading(new Vector2d(-22, -17), Math.toRadians(227))
                                .waitSeconds(1.7)
                                .strafeTo(new Vector2d(0, -25))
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

            }

            return true; // Continue running
        }
    }

    private static class PathTwoSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Function<Long, Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathTwoSequentialAction(MecanumDrive drive, Function<Long, Action> shooter) {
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
                                .afterDisp(5, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(50, 0), Math.toRadians(200))
                                .waitSeconds(4)
//                                .strafeToLinearHeading(new Vector2d(34.5, -10), Math.toRadians(99))
                                .strafeToLinearHeading(new Vector2d(50, -30), Math.toRadians(99))
                                .build();
                        break;

                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 11, slowMaxAccel)
                                .strafeTo(new Vector2d(34.5, -33))
                                .strafeTo(new Vector2d(34.5, -34))
                                .strafeTo(new Vector2d(34.5, -36))
                                .build();
                        break;

                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(30, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(37, -11), Math.toRadians(196))
                                .waitSeconds(1.7)
                                .strafeToLinearHeading(new Vector2d(18, -50), Math.toRadians(180))
                                .build();
                        break;

                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 7 , slowMaxAccel)

                                .strafeTo(new Vector2d(37, -52))
                                .strafeTo(new Vector2d(48.5, -52))
                                .strafeTo(new Vector2d(53, -52))
                                .build();
                        break;

                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(30, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(35, -16), Math.toRadians(208))
                                .waitSeconds(1.7)
                                .strafeTo(new Vector2d(35, -38))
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

    private static class PathThreeSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Function<Long, Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathThreeSequentialAction(MecanumDrive drive, Function<Long, Action> shooter) {
            this.drive = drive;
            this.shooter = shooter;
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.1;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.1;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (currentSegment == null) {
                if (segmentIndex >= 7) {
                    return false;
                }

                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();

                switch (segmentIndex) {
                    case 0:
                        // MIRRORED FIRST SEGMENT
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(25, shooter.apply((long) 2700))
                                .strafeToLinearHeading(new Vector2d(-26, 28), Math.toRadians(143))
                                .waitSeconds(2)
                                .strafeToLinearHeading(new Vector2d(-14, 33), Math.toRadians(-112))
                                .build();
                        break;

                    case 1:
                        // MIRRORED SLOW SPEED SEGMENT
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(-14, 47))
                                .strafeTo(new Vector2d(-14, 49))
                                .build();
                        break;

                    case 2:
                        // MIRRORED THIRD SEGMENT
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(20, shooter.apply((long) 3800))
                                .strafeToLinearHeading(new Vector2d(-7, 30), Math.toRadians(163)) // 400°
                                .waitSeconds(1.7)
                                .strafeToLinearHeading(new Vector2d(11, 50), Math.toRadians(-89)) // this lower
                                .build();
                        break;

                    case 3:
                        // MIRRORED FOURTH SEGMENT
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.3, slowMaxAccel)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(11, 60))
                                .strafeTo(new Vector2d(11, 63))
                                .strafeTo(new Vector2d(11, 66))
                                .build();
                        break;

                    case 4:
                        // MIRRORED FINAL SEGMENT
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(40, shooter.apply((long) 3800))
                                .strafeToLinearHeading(new Vector2d(-4, 32), Math.toRadians(169)) // 405°
                                .waitSeconds(1.7)
//                                .strafeTo(new Vector2d(10, 60))
                                .strafeToLinearHeading(new Vector2d(36.5, 57), Math.toRadians(-81))
                                .build();
                        break;
                    case 5:
                        // MIRRORED FOURTH SEGMENT
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.7, slowMaxAccel)
                                .waitSeconds(0.1)
                                .strafeTo(new Vector2d(36.5, 59.5))
                                .strafeTo(new Vector2d(36.5, 70))
                                .build();
                        break;
                    case 6:
                        // MIRRORED FINAL SEGMENT
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(49, shooter.apply((long) 4500))
                                .strafeToLinearHeading(new Vector2d(5, 34), Math.toRadians(174)) // 405°
                                .waitSeconds(1.7)
                                .strafeTo(new Vector2d(10, 60))
                                .build();
                        break;
                }
            }

            boolean segmentRunning = currentSegment.run(packet);

            if (!segmentRunning) {
                // Segment completed, move to next
                currentSegment = null;
                segmentIndex++;
                // Check if we've completed all segments

            }

            return true; // Continue running
        }
    }

    private static class PathFourSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Function<Long, Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathFourSequentialAction(MecanumDrive drive, Function<Long, Action> shooter) {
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
                        // turnTo(195) → turnTo(180 - 195 = -15°)
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeTo(new Vector2d(50, 0))
                                .turn(Math.toRadians(-14)) // = 375°
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(new Vector2d(28, 12), Math.toRadians(-92))
                                .build();
                        break;

                    case 1:
                        // (31.5, -45) → (-31.5, -45)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9, slowMaxAccel)
                                .strafeTo(new Vector2d(28, 43))
                                .build();
                        break;

                    case 2:
                        // (45, 0) heading 193° → (-45, 0), heading = 180 - 193 = -13°
                        // (35, -50) heading 180° → (-35, -50), heading stays 0° (since 180 - 180 = 0)
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(5, shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(new Vector2d(44, 1), Math.toRadians(158)) // = 364°
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(new Vector2d(5, 65), Math.toRadians(180))
                                .build();
                        break;

                    case 3:
                        // (55, -50) → (-55, -50)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9, slowMaxAccel)
                                .strafeTo(new Vector2d(30, 65))
                                .build();
                        break;

                    case 4:
                        // (30, -5) heading 203° → (-30, -5), heading = 180 - 203 = -23°
                        // (20, -15) → (-20, -15)
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(new Vector2d(53, -3), Math.toRadians(133)) // = 383°
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeTo(new Vector2d(33, 15))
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

    private static class PathFiveSequentialAction implements Action {
        private final MecanumDrive drive;
        private final Function<Long, Action> shooter;
        private int segmentIndex = 0;
        private Action currentSegment;
        double slowMaxWheelVel;
        double slowMaxAccel;

        PathFiveSequentialAction(MecanumDrive drive, Function<Long, Action> shooter) {
            this.drive = drive;
            this.shooter = shooter;
            this.slowMaxWheelVel = drive.PARAMS.maxWheelVel * 0.1;
            this.slowMaxAccel = drive.PARAMS.maxProfileAccel * 0.1;

        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            if (currentSegment == null) {
                // Check if all segments are complete
                if (segmentIndex >= 7) {
                    return false;
                }

                // Initialize or move to next segment
                drive.updatePoseEstimate();
                Pose2d currentPose = drive.localizer.getPose();

                switch (segmentIndex) {
                    case 0:
                        // First segment - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(5, shooter.apply((long) 3000))
                            .strafeToLinearHeading(new Vector2d(50, 0), Math.toRadians(200))
                            .waitSeconds(2.8)

                                .build();
                        break;
                    case 1:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(new Vector2d(56, -55), Math.toRadians(90))

                                .build();
                        break;
                    case 2:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(20, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(50, 0), Math.toRadians(200))
                                .waitSeconds(2.8)

                                .build();
                        break;
                    case 3:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(new Vector2d(56, -55), Math.toRadians(90))

                                .build();
                        break;
                    case 4:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(20, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(50, 0), Math.toRadians(200))
                                .waitSeconds(2.8)
                                .build();
                        break;
                    case 5:
                        // Slow speed segment (50% of normal max velocity)
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(new Vector2d(56, -55), Math.toRadians(90))

                                .build();
                        break;
                    case 6:
                        // Remaining segments - normal speed
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(20, shooter.apply((long) 3000))
                                .strafeToLinearHeading(new Vector2d(50, 0), Math.toRadians(200))
                                .waitSeconds(2.8)
                                .strafeToLinearHeading(new Vector2d(56, -30), Math.toRadians(90))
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

            }

            return true; // Continue running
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
        private long timeout;

        ShootAction(long timeoutMs) {
            this.timeout = timeoutMs;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {
            switch (phase) {
                case INIT:
                    if (outtake == null) {
                        return false;
                    }

                    // Check if shooting is already in progress (from another ShootAction instance)
                    boolean alreadyFiring = outtake.isFiring();

                    // if (alreadyFiring) {
                    // // Shooting already started (likely from afterDisp), just monitor it
                    // // Get current state to avoid counting cycles that already happened
                    // previousPusherState = outtake.getPusherState();
                    // startTime = System.currentTimeMillis();
                    // hasFired = true; // Assume firing has started
                    // completedCycles = 0; // Start counting from now
                    // cycleCompleteTime = 0;
                    // // Use current angle/velocity settings - don't override
                    // requestedAngle = outtake.getAngle();
                    // requestedVelocity = fallbackVelocity(); // Approximate - actual velocity is
                    // already set
                    // usingBallistics = false; // Can't recompute if already firing
                    // ballisticStatus = "Monitoring existing shooting";
                    // phase = Phase.RUNNING;
                    // } else {
                    // Start new shooting sequence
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
                    // }
                    break;

                case RUNNING:
                    intake.start();
                    transfer.forward();
                    // Always call updateFiring - it's designed to be called repeatedly
                    // The OuttakeSubsystem state machine handles concurrent calls safely
                    outtake.updateFiring(true, requestedVelocity);
                    if (outtake.isFiring()) {
                        hasFired = true;
                    }

                    // Check if pusher has completed a full cycle (reached WAITING_AT_REST state)
                    // This indicates the ball has been pushed and the pusher is returning
                    String pusherState = outtake.getPusherState();
                    // Detect cycle completion: transition TO WAITING_AT_REST FROM another state
                    // after firing
                    boolean transitionedToRest = hasFired &&
                            "WAITING_AT_REST".equals(pusherState) &&
                            !"WAITING_AT_REST".equals(previousPusherState);

                    if (transitionedToRest) {
                        completedCycles++;
                        cycleCompleteTime = System.currentTimeMillis();
                    }

                    // Update previous state for next iteration
                    previousPusherState = pusherState;

                    boolean timedOut = System.currentTimeMillis() - startTime >= timeout;
                    // Move to reset when target cycles complete or timeout reached
                    // Also check if shooting stopped (another instance finished) and we've fired at
                    // least once
                    boolean shootingStopped = !outtake.isFiring() && hasFired;
                    boolean reachedTargetCycles = completedCycles >= TARGET_CYCLES;
                    // If shooting stopped externally and we've completed at least one cycle, we're
                    // done
                    // This handles the case where the first instance (afterDisp) completes before
                    // us
                    // if (reachedTargetCycles || timedOut || (shootingStopped && completedCycles >
                    // 0)) {
                    if (timedOut) {
                        resetStartTime = System.currentTimeMillis();
                        phase = Phase.RESET;
                    }
                    break;

                case RESET:
                    // Only stop firing if we're the one controlling it
                    // If another instance is still running, let it finish
                    if (outtake.isFiring()) {
                        outtake.updateFiring(false, 0.0);
                    }
                    if (System.currentTimeMillis() - resetStartTime >= SHOOT_RELEASE_MS) {
                        // Only stop if we're sure we're done (check if another instance is still
                        // active)
                        // For safety, always call stop - it's idempotent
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
            packet.put("Timeout", timeout);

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
                        if (i > 0)
                            tagIds.append(", ");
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
            // Temporal filtering requires STABILITY_FRAMES_REQUIRED (5) frames for stable
            // detection
            // We need to give it enough update cycles to build up the detection history

            ballisticStatus = "Starting detection...";
            ballisticDetectionAttempts = 0;

            // First, ensure camera configuration is complete by doing a few updates
            // Camera config happens asynchronously in update(), so we need to call it
            // multiple times
            // for (int i = 0; i < 3; i++) {
            // vision.update(false, true, intake, transfer);
            // try {
            // Thread.sleep(50); // Give camera config time to progress
            // } catch (InterruptedException e) {
            // Thread.currentThread().interrupt();
            // break;
            // }
            // }

            // Now perform detection updates - need at least 5-6 frames for temporal
            // filtering
            // The temporal filter requires STABILITY_FRAMES_REQUIRED (5) consistent frames
            // for (int i = 0; i < 8; i++) {
            // ballisticDetectionAttempts++;
            // vision.update(false, true, intake, transfer);

            // boolean hasTarget = vision.hasTarget();

            // if (hasTarget) {
            // // Found target, but continue a bit more to ensure it's stable
            // // Temporal filter needs multiple consecutive stable frames
            // try {
            // Thread.sleep(30); // Small delay between updates for stable detection
            // } catch (InterruptedException e) {
            // Thread.currentThread().interrupt();
            // break;
            // }
            // // Check again after a few more frames to ensure stability
            // if (i >= 5 && vision.hasTarget()) {
            // ballisticStatus = "Stable target found";
            // break; // Stable target found
            // }
            // } else {
            // try {
            // Thread.sleep(30); // Small delay between updates
            // } catch (InterruptedException e) {
            // Thread.currentThread().interrupt();
            // break;
            // }
            // }
            // }

            // if (!vision.hasTarget()) {
            // ballisticStatus = String.format("No target after %d attempts",
            // ballisticDetectionAttempts);
            // return false;
            // }

            double targetDistance = 0;
            if (selectedPath == PathSpec.PATH_ONE || selectedPath == PathSpec.PATH_THREE) {
                targetDistance = 54;

            }
            if (selectedPath == PathSpec.PATH_TWO || selectedPath == PathSpec.PATH_FOUR) {
                targetDistance = 138;

            }

            boolean solvable = ballistics.calculate(vision.getTargetX(), targetDistance);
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
