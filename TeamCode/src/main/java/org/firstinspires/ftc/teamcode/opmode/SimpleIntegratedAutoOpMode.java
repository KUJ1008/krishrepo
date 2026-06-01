package org.firstinspires.ftc.teamcode.opmode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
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
@Config
@Autonomous(name = "🤖 SimpleIntegratedAutoOpMode", group = "Competition")
public class SimpleIntegratedAutoOpMode extends LinearOpMode {

    /** Dashboard-tunable waypoints for Path 1 Blue (PathOneSequentialAction). */
    public static class PathOneConfig {
        public double start1_x = -49.0;
        public double start2_y = -49.0;
        public double start3_headingDeg = 234.0;

        // Segment 0 — shoot position, then intake position
        public double seg0_pre1_shootDispIn = 25.0;
        public double seg0_pt1_shootX = -27.0;
        public double seg0_pt1_shootY = -30.0;
        public double seg0_pt1_shootHeadingDeg = 231.0;
        public double seg0_pt1_waitSec = 1.7;
        public double seg0_pt2_intakeX = -15;
        public double seg0_pt2_intakeY = -36.0;
        public double seg0_pt2_intakeHeadingDeg = 123.0;

        // Segment 1 — slow intake run
        public double seg1_pre1_waitSec = 0.1;
        public double seg1_pt1_x = -10.5;
        public double seg1_pt1_y = -38.0;
        public double seg1_pt2_x = -10.5;
        public double seg1_pt2_y = -39.0;
        public double seg1_pt3_x = -10.5;
        public double seg1_pt3_y = -42.0;

        // Segment 2 — shoot position, then intake position
        public double seg2_pre1_shootDispIn = 22.0;
        public double seg2_pt1_shootX = -20.0;
        public double seg2_pt1_shootY = -16.0;
        public double seg2_pt1_shootHeadingDeg = 222.0;
        public double seg2_pt1_waitSec = 1.7;
        public double seg2_pt2_intakeX = 13.0;
        public double seg2_pt2_intakeY = -26.0;
        public double seg2_pt2_intakeHeadingDeg = 112.0;

        // Segment 3 — slow intake run
        public double seg3_pre1_waitSec = 0.1;
        public double seg3_pt1_x = 13.0;
        public double seg3_pt1_y = -38.0;
        public double seg3_pt2_x = 13.0;
        public double seg3_pt2_y = -39.0;
        public double seg3_pt3_x = 13.0;
        public double seg3_pt3_y = -41.0;

        // Segment 4 — shoot position, then intake position
        public double seg4_pre1_shootDispIn = 37.0;
        public double seg4_pt1_shootX = -24.0;
        public double seg4_pt1_shootY = -20.0;
        public double seg4_pt1_shootHeadingDeg = 224.0;
        public double seg4_pt1_waitSec = 1.7;
        public double seg4_pt2_intakeX = 30.0;
        public double seg4_pt2_intakeY = -22.0;
        public double seg4_pt2_intakeHeadingDeg = 112.0;

        // Segment 5 — slow intake run
        public double seg5_pre1_waitSec = 0.1;
        public double seg5_pt1_x = 30.0;
        public double seg5_pt1_y = -38.0;
        public double seg5_pt2_x = 30.0;
        public double seg5_pt2_y = -39.0;
        public double seg5_pt3_x = 30.0;
        public double seg5_pt3_y = -41.0;

        // Segment 6 — shoot position, then end position
        public double seg6_pre1_shootDispIn = 50.0;
        public double seg6_pt1_shootX = -22.0;
        public double seg6_pt1_shootY = -17.0;
        public double seg6_pt1_shootHeadingDeg = 227.0;
        public double seg6_pt1_waitSec = 1.7;
        public double seg6_pt2_endX = 0.0;
        public double seg6_pt2_endY = -25.0;
    }

    /** Dashboard-tunable waypoints for Path 2 Blue (PathTwoSequentialAction). */
    public static class PathTwoConfig {
        public double start1_x = 55.0;
        public double start2_y = 0.0;
        public double start3_headingDeg = 180.0;

        // Segment 0 — shoot position, then intake position
        public double seg0_pre1_shootDispIn = 5.0;
        public double seg0_pt1_shootX = 50.0;
        public double seg0_pt1_shootY = 0.0;
        public double seg0_pt1_shootHeadingDeg = 200.0;
        public double seg0_pt1_waitSec = 4.0;
        public double seg0_pt2_intakeX = 50.0;
        public double seg0_pt2_intakeY = -30.0;
        public double seg0_pt2_intakeHeadingDeg = 99.0;

        // Segment 1 — slow intake run
        public double seg1_pt1_x = 34.5;
        public double seg1_pt1_y = -33.0;
        public double seg1_pt2_x = 34.5;
        public double seg1_pt2_y = -34.0;
        public double seg1_pt3_x = 34.5;
        public double seg1_pt3_y = -36.0;

        // Segment 2 — shoot position, then intake position
        public double seg2_pre1_shootDispIn = 30.0;
        public double seg2_pt1_shootX = 37.0;
        public double seg2_pt1_shootY = -11.0;
        public double seg2_pt1_shootHeadingDeg = 196.0;
        public double seg2_pt1_waitSec = 1.7;
        public double seg2_pt2_intakeX = 18.0;
        public double seg2_pt2_intakeY = -50.0;
        public double seg2_pt2_intakeHeadingDeg = 180.0;

        // Segment 3 — slow intake run
        public double seg3_pt1_x = 37.0;
        public double seg3_pt1_y = -52.0;
        public double seg3_pt2_x = 48.5;
        public double seg3_pt2_y = -52.0;
        public double seg3_pt3_x = 53.0;
        public double seg3_pt3_y = -52.0;

        // Segment 4 — shoot position, then end position
        public double seg4_pre1_shootDispIn = 30.0;
        public double seg4_pt1_shootX = 35.0;
        public double seg4_pt1_shootY = -16.0;
        public double seg4_pt1_shootHeadingDeg = 208.0;
        public double seg4_pt1_waitSec = 1.7;
        public double seg4_pt2_endX = 35.0;
        public double seg4_pt2_endY = -38.0;
    }

    /** Dashboard-tunable waypoints for Path 1 Red (PathThreeSequentialAction). */
    public static class PathThreeConfig {
        public double start1_x = -49.0;
        public double start2_y = 49.0;
        public double start3_headingDeg = 145.0;

        // Segment 0 — shoot position, then intake position
        public double seg0_pre1_shootDispIn = 25.0;
        public double seg0_pt1_shootX = -26.0;
        public double seg0_pt1_shootY = 28.0;
        public double seg0_pt1_shootHeadingDeg = 143.0;
        public double seg0_pt1_waitSec = 2.0;
        public double seg0_pt2_intakeX = -14.0;
        public double seg0_pt2_intakeY = 33.0;
        public double seg0_pt2_intakeHeadingDeg = -112.0;

        // Segment 1 — slow intake run
        public double seg1_pre1_waitSec = 0.1;
        public double seg1_pt1_x = -14.0;
        public double seg1_pt1_y = 47.0;
        public double seg1_pt2_x = -14.0;
        public double seg1_pt2_y = 49.0;

        // Segment 2 — shoot position, then intake position
        public double seg2_pre1_shootDispIn = 20.0;
        public double seg2_pt1_shootX = -7.0;
        public double seg2_pt1_shootY = 30.0;
        public double seg2_pt1_shootHeadingDeg = 163.0;
        public double seg2_pt1_waitSec = 1.7;
        public double seg2_pt2_intakeX = 11.0;
        public double seg2_pt2_intakeY = 50.0;
        public double seg2_pt2_intakeHeadingDeg = -89.0;

        // Segment 3 — slow intake run
        public double seg3_pre1_waitSec = 0.1;
        public double seg3_pt1_x = 11.0;
        public double seg3_pt1_y = 60.0;
        public double seg3_pt2_x = 11.0;
        public double seg3_pt2_y = 63.0;
        public double seg3_pt3_x = 11.0;
        public double seg3_pt3_y = 66.0;

        // Segment 4 — shoot position, then intake position
        public double seg4_pre1_shootDispIn = 40.0;
        public double seg4_pt1_shootX = -4.0;
        public double seg4_pt1_shootY = 32.0;
        public double seg4_pt1_shootHeadingDeg = 169.0;
        public double seg4_pt1_waitSec = 1.7;
        public double seg4_pt2_intakeX = 36.5;
        public double seg4_pt2_intakeY = 57.0;
        public double seg4_pt2_intakeHeadingDeg = -81.0;

        // Segment 5 — slow intake run
        public double seg5_pre1_waitSec = 0.1;
        public double seg5_pt1_x = 36.5;
        public double seg5_pt1_y = 59.5;
        public double seg5_pt2_x = 36.5;
        public double seg5_pt2_y = 70.0;

        // Segment 6 — shoot position, then end position
        public double seg6_pre1_shootDispIn = 49.0;
        public double seg6_pt1_shootX = 5.0;
        public double seg6_pt1_shootY = 34.0;
        public double seg6_pt1_shootHeadingDeg = 174.0;
        public double seg6_pt1_waitSec = 1.7;
        public double seg6_pt2_endX = 10.0;
        public double seg6_pt2_endY = 60.0;
    }

    /** Dashboard-tunable waypoints for Path 2 Red (PathFourSequentialAction). */
    public static class PathFourConfig {
        public double start1_x = 55.0;
        public double start2_y = 0.0;
        public double start3_headingDeg = 180.0;

        // Segment 0 — drive, turn, then intake position
        public double seg0_pt1_x = 50.0;
        public double seg0_pt1_y = 0.0;
        public double seg0_pt2_turnHeadingDeg = -14.0;
        public double seg0_pt3_intakeX = 28.0;
        public double seg0_pt3_intakeY = 12.0;
        public double seg0_pt3_intakeHeadingDeg = -92.0;

        // Segment 1 — slow intake run
        public double seg1_pt1_x = 28.0;
        public double seg1_pt1_y = 43.0;

        // Segment 2 — shoot position, then intake position
        public double seg2_pre1_shootDispIn = 5.0;
        public double seg2_pt1_shootX = 44.0;
        public double seg2_pt1_shootY = 1.0;
        public double seg2_pt1_shootHeadingDeg = 158.0;
        public double seg2_pt2_intakeX = 5.0;
        public double seg2_pt2_intakeY = 65.0;
        public double seg2_pt2_intakeHeadingDeg = 180.0;

        // Segment 3 — slow intake run
        public double seg3_pt1_x = 30.0;
        public double seg3_pt1_y = 65.0;

        // Segment 4 — shoot position, then end position
        public double seg4_pt1_shootX = 53.0;
        public double seg4_pt1_shootY = -3.0;
        public double seg4_pt1_shootHeadingDeg = 133.0;
        public double seg4_pt2_endX = 33.0;
        public double seg4_pt2_endY = 15.0;
    }

    /** Dashboard-tunable waypoints for Path 3 Blue (PathFiveSequentialAction). */
    public static class PathFiveConfig {
        public double start1_x = -49.0;
        public double start2_y = -49.0;
        public double start3_headingDeg = 234.0;

        // Segments 0, 2, 4, 6 — shoot positions
        public double pt1_shootX = 50.0;
        public double pt1_shootY = 0.0;
        public double pt1_shootHeadingDeg = 200.0;
        public double pt1_waitSec = 2.8;

        // Segments 1, 3, 5 — slow intake positions
        public double pt2_intakeX = 56.0;
        public double pt2_intakeY = -55.0;
        public double pt2_intakeHeadingDeg = 90.0;

        // Segment 6 — final intake position
        public double pt3_intakeX = 56.0;
        public double pt3_intakeY = -30.0;
        public double pt3_intakeHeadingDeg = 90.0;

        public double seg0_pre1_shootDispIn = 5.0;
        public double seg2_pre1_shootDispIn = 20.0;
        public double seg4_pre1_shootDispIn = 20.0;
        public double seg6_pre1_shootDispIn = 20.0;
    }

    public static PathOneConfig pathOne = new PathOneConfig();
    public static PathTwoConfig pathTwo = new PathTwoConfig();
    public static PathThreeConfig pathThree = new PathThreeConfig();
    public static PathFourConfig pathFour = new PathFourConfig();
    public static PathFiveConfig pathFive = new PathFiveConfig();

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
        dashboard.updateConfig();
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
        PATH_ONE("Path 1 Blue") {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                return new PathOneSequentialAction(drive, shooter);
            }

            @Override
            Pose2d getStartPose() {
                return new Pose2d(pathOne.start1_x, pathOne.start2_y,
                        Math.toRadians(pathOne.start3_headingDeg));
            }
        },
        PATH_TWO("Path 2 Blue") {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                return new PathTwoSequentialAction(drive, shooter);
            }

            @Override
            Pose2d getStartPose() {
                return new Pose2d(pathTwo.start1_x, pathTwo.start2_y,
                        Math.toRadians(pathTwo.start3_headingDeg));
            }
        },
        PATH_THREE("Path 1 Red") {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                return new PathThreeSequentialAction(drive, shooter);
            }

            @Override
            Pose2d getStartPose() {
                return new Pose2d(pathThree.start1_x, pathThree.start2_y,
                        Math.toRadians(pathThree.start3_headingDeg));
            }
        },
        PATH_FOUR("Path 2 Red") {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                return new PathFourSequentialAction(drive, shooter);
            }

            @Override
            Pose2d getStartPose() {
                return new Pose2d(pathFour.start1_x, pathFour.start2_y,
                        Math.toRadians(pathFour.start3_headingDeg));
            }
        },
        PATH_FIVE("Path 3 Blue") {
            @Override
            Action buildTrajectory(
                    MecanumDrive drive, Function<Long, Action> shooter) {
                return new PathFiveSequentialAction(drive, shooter);
            }

            @Override
            Pose2d getStartPose() {
                return new Pose2d(pathFive.start1_x, pathFive.start2_y,
                        Math.toRadians(pathFive.start3_headingDeg));
            }
        };

        private final String label;

        PathSpec(String label) {
            this.label = label;
        }

        String getLabel() {
            return label;
        }

        abstract Pose2d getStartPose();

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

                                .afterDisp(pathOne.seg0_pre1_shootDispIn, shooter.apply((long) 2700))

                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg0_pt1_shootX, pathOne.seg0_pt1_shootY),
                                        Math.toRadians(pathOne.seg0_pt1_shootHeadingDeg))
                                .waitSeconds(pathOne.seg0_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg0_pt2_intakeX, pathOne.seg0_pt2_intakeY),
                                        Math.toRadians(pathOne.seg0_pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel + 5)
                                .waitSeconds(pathOne.seg1_pre1_waitSec)
                                .strafeTo(new Vector2d(pathOne.seg1_pt1_x, pathOne.seg1_pt1_y))
                                .strafeTo(new Vector2d(pathOne.seg1_pt2_x, pathOne.seg1_pt2_y))
                                .strafeTo(new Vector2d(pathOne.seg1_pt3_x, pathOne.seg1_pt3_y))
                                .build();
                        break;
                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathOne.seg2_pre1_shootDispIn, shooter.apply((long) 3800))
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg2_pt1_shootX, pathOne.seg2_pt1_shootY),
                                        Math.toRadians(pathOne.seg2_pt1_shootHeadingDeg))
                                .waitSeconds(pathOne.seg2_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg2_pt2_intakeX, pathOne.seg2_pt2_intakeY),
                                        Math.toRadians(pathOne.seg2_pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel)
                                .waitSeconds(pathOne.seg3_pre1_waitSec)
                                .strafeTo(new Vector2d(pathOne.seg3_pt1_x, pathOne.seg3_pt1_y))
                                .strafeTo(new Vector2d(pathOne.seg3_pt2_x, pathOne.seg3_pt2_y))
                                .strafeTo(new Vector2d(pathOne.seg3_pt3_x, pathOne.seg3_pt3_y))
                                .build();
                        break;
                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathOne.seg4_pre1_shootDispIn, shooter.apply((long) 3400))
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg4_pt1_shootX, pathOne.seg4_pt1_shootY),
                                        Math.toRadians(pathOne.seg4_pt1_shootHeadingDeg))
                                .waitSeconds(pathOne.seg4_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg4_pt2_intakeX, pathOne.seg4_pt2_intakeY),
                                        Math.toRadians(pathOne.seg4_pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 5:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 11, slowMaxAccel)
                                .waitSeconds(pathOne.seg5_pre1_waitSec)
                                .strafeTo(new Vector2d(pathOne.seg5_pt1_x, pathOne.seg5_pt1_y))
                                .strafeTo(new Vector2d(pathOne.seg5_pt2_x, pathOne.seg5_pt2_y))
                                .strafeTo(new Vector2d(pathOne.seg5_pt3_x, pathOne.seg5_pt3_y))
                                .build();
                        break;
                    case 6:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathOne.seg6_pre1_shootDispIn, shooter.apply((long) 4500))
                                .strafeToLinearHeading(
                                        new Vector2d(pathOne.seg6_pt1_shootX, pathOne.seg6_pt1_shootY),
                                        Math.toRadians(pathOne.seg6_pt1_shootHeadingDeg))
                                .waitSeconds(pathOne.seg6_pt1_waitSec)
                                .strafeTo(new Vector2d(pathOne.seg6_pt2_endX, pathOne.seg6_pt2_endY))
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
                                .afterDisp(pathTwo.seg0_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathTwo.seg0_pt1_shootX, pathTwo.seg0_pt1_shootY),
                                        Math.toRadians(pathTwo.seg0_pt1_shootHeadingDeg))
                                .waitSeconds(pathTwo.seg0_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathTwo.seg0_pt2_intakeX, pathTwo.seg0_pt2_intakeY),
                                        Math.toRadians(pathTwo.seg0_pt2_intakeHeadingDeg))
                                .build();
                        break;

                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 11, slowMaxAccel)
                                .strafeTo(new Vector2d(pathTwo.seg1_pt1_x, pathTwo.seg1_pt1_y))
                                .strafeTo(new Vector2d(pathTwo.seg1_pt2_x, pathTwo.seg1_pt2_y))
                                .strafeTo(new Vector2d(pathTwo.seg1_pt3_x, pathTwo.seg1_pt3_y))
                                .build();
                        break;

                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathTwo.seg2_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathTwo.seg2_pt1_shootX, pathTwo.seg2_pt1_shootY),
                                        Math.toRadians(pathTwo.seg2_pt1_shootHeadingDeg))
                                .waitSeconds(pathTwo.seg2_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathTwo.seg2_pt2_intakeX, pathTwo.seg2_pt2_intakeY),
                                        Math.toRadians(pathTwo.seg2_pt2_intakeHeadingDeg))
                                .build();
                        break;

                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 7 , slowMaxAccel)
                                .strafeTo(new Vector2d(pathTwo.seg3_pt1_x, pathTwo.seg3_pt1_y))
                                .strafeTo(new Vector2d(pathTwo.seg3_pt2_x, pathTwo.seg3_pt2_y))
                                .strafeTo(new Vector2d(pathTwo.seg3_pt3_x, pathTwo.seg3_pt3_y))
                                .build();
                        break;

                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathTwo.seg4_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathTwo.seg4_pt1_shootX, pathTwo.seg4_pt1_shootY),
                                        Math.toRadians(pathTwo.seg4_pt1_shootHeadingDeg))
                                .waitSeconds(pathTwo.seg4_pt1_waitSec)
                                .strafeTo(new Vector2d(pathTwo.seg4_pt2_endX, pathTwo.seg4_pt2_endY))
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
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathThree.seg0_pre1_shootDispIn, shooter.apply((long) 2700))
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg0_pt1_shootX, pathThree.seg0_pt1_shootY),
                                        Math.toRadians(pathThree.seg0_pt1_shootHeadingDeg))
                                .waitSeconds(pathThree.seg0_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg0_pt2_intakeX, pathThree.seg0_pt2_intakeY),
                                        Math.toRadians(pathThree.seg0_pt2_intakeHeadingDeg))
                                .build();
                        break;

                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 10, slowMaxAccel)
                                .waitSeconds(pathThree.seg1_pre1_waitSec)
                                .strafeTo(new Vector2d(pathThree.seg1_pt1_x, pathThree.seg1_pt1_y))
                                .strafeTo(new Vector2d(pathThree.seg1_pt2_x, pathThree.seg1_pt2_y))
                                .build();
                        break;

                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathThree.seg2_pre1_shootDispIn, shooter.apply((long) 3800))
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg2_pt1_shootX, pathThree.seg2_pt1_shootY),
                                        Math.toRadians(pathThree.seg2_pt1_shootHeadingDeg))
                                .waitSeconds(pathThree.seg2_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg2_pt2_intakeX, pathThree.seg2_pt2_intakeY),
                                        Math.toRadians(pathThree.seg2_pt2_intakeHeadingDeg))
                                .build();
                        break;

                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.3, slowMaxAccel)
                                .waitSeconds(pathThree.seg3_pre1_waitSec)
                                .strafeTo(new Vector2d(pathThree.seg3_pt1_x, pathThree.seg3_pt1_y))
                                .strafeTo(new Vector2d(pathThree.seg3_pt2_x, pathThree.seg3_pt2_y))
                                .strafeTo(new Vector2d(pathThree.seg3_pt3_x, pathThree.seg3_pt3_y))
                                .build();
                        break;

                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathThree.seg4_pre1_shootDispIn, shooter.apply((long) 3800))
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg4_pt1_shootX, pathThree.seg4_pt1_shootY),
                                        Math.toRadians(pathThree.seg4_pt1_shootHeadingDeg))
                                .waitSeconds(pathThree.seg4_pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg4_pt2_intakeX, pathThree.seg4_pt2_intakeY),
                                        Math.toRadians(pathThree.seg4_pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 5:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.7, slowMaxAccel)
                                .waitSeconds(pathThree.seg5_pre1_waitSec)
                                .strafeTo(new Vector2d(pathThree.seg5_pt1_x, pathThree.seg5_pt1_y))
                                .strafeTo(new Vector2d(pathThree.seg5_pt2_x, pathThree.seg5_pt2_y))
                                .build();
                        break;
                    case 6:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathThree.seg6_pre1_shootDispIn, shooter.apply((long) 4500))
                                .strafeToLinearHeading(
                                        new Vector2d(pathThree.seg6_pt1_shootX, pathThree.seg6_pt1_shootY),
                                        Math.toRadians(pathThree.seg6_pt1_shootHeadingDeg))
                                .waitSeconds(pathThree.seg6_pt1_waitSec)
                                .strafeTo(new Vector2d(pathThree.seg6_pt2_endX, pathThree.seg6_pt2_endY))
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
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeTo(new Vector2d(pathFour.seg0_pt1_x, pathFour.seg0_pt1_y))
                                .turn(Math.toRadians(pathFour.seg0_pt2_turnHeadingDeg))
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFour.seg0_pt3_intakeX, pathFour.seg0_pt3_intakeY),
                                        Math.toRadians(pathFour.seg0_pt3_intakeHeadingDeg))
                                .build();
                        break;

                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9, slowMaxAccel)
                                .strafeTo(new Vector2d(pathFour.seg1_pt1_x, pathFour.seg1_pt1_y))
                                .build();
                        break;

                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathFour.seg2_pre1_shootDispIn, shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFour.seg2_pt1_shootX, pathFour.seg2_pt1_shootY),
                                        Math.toRadians(pathFour.seg2_pt1_shootHeadingDeg))
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFour.seg2_pt2_intakeX, pathFour.seg2_pt2_intakeY),
                                        Math.toRadians(pathFour.seg2_pt2_intakeHeadingDeg))
                                .build();
                        break;

                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9, slowMaxAccel)
                                .strafeTo(new Vector2d(pathFour.seg3_pt1_x, pathFour.seg3_pt1_y))
                                .build();
                        break;

                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .strafeToLinearHeading(
                                        new Vector2d(pathFour.seg4_pt1_shootX, pathFour.seg4_pt1_shootY),
                                        Math.toRadians(pathFour.seg4_pt1_shootHeadingDeg))
                                .stopAndAdd(shooter.apply(SHOOT_TIMEOUT_MS))
                                .strafeTo(new Vector2d(pathFour.seg4_pt2_endX, pathFour.seg4_pt2_endY))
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
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathFive.seg0_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt1_shootX, pathFive.pt1_shootY),
                                        Math.toRadians(pathFive.pt1_shootHeadingDeg))
                                .waitSeconds(pathFive.pt1_waitSec)
                                .build();
                        break;
                    case 1:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt2_intakeX, pathFive.pt2_intakeY),
                                        Math.toRadians(pathFive.pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 2:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathFive.seg2_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt1_shootX, pathFive.pt1_shootY),
                                        Math.toRadians(pathFive.pt1_shootHeadingDeg))
                                .waitSeconds(pathFive.pt1_waitSec)
                                .build();
                        break;
                    case 3:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt2_intakeX, pathFive.pt2_intakeY),
                                        Math.toRadians(pathFive.pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 4:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathFive.seg4_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt1_shootX, pathFive.pt1_shootY),
                                        Math.toRadians(pathFive.pt1_shootHeadingDeg))
                                .waitSeconds(pathFive.pt1_waitSec)
                                .build();
                        break;
                    case 5:
                        currentSegment = drive.actionBuilder(currentPose, slowMaxWheelVel - 9.5, slowMaxAccel - 9.5)
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt2_intakeX, pathFive.pt2_intakeY),
                                        Math.toRadians(pathFive.pt2_intakeHeadingDeg))
                                .build();
                        break;
                    case 6:
                        currentSegment = drive.actionBuilder(currentPose)
                                .afterDisp(pathFive.seg6_pre1_shootDispIn, shooter.apply((long) 3000))
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt1_shootX, pathFive.pt1_shootY),
                                        Math.toRadians(pathFive.pt1_shootHeadingDeg))
                                .waitSeconds(pathFive.pt1_waitSec)
                                .strafeToLinearHeading(
                                        new Vector2d(pathFive.pt3_intakeX, pathFive.pt3_intakeY),
                                        Math.toRadians(pathFive.pt3_intakeHeadingDeg))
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
                    // Always call updateFiring - it's designed to be called repeatedly
                    // The OuttakeSubsystem state machine handles concurrent calls safely
                    outtake.updateFiring(true, requestedVelocity, transfer);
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
                        outtake.updateFiring(false, 0.0, transfer);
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
