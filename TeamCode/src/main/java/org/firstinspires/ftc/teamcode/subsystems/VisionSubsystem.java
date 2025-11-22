package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * VisionSubsystem - Manages AprilTag detection and camera control
 * 
 * Responsibilities:
 * - Initialize camera and AprilTag processor
 * - Configure camera settings (exposure, gain, focus)
 * - Detect and track AprilTag targets
 * - Provide target information for aiming and alignment
 */
public class VisionSubsystem {

    // ==================== CONFIGURATION PARAMETERS ====================

    public static class Params {
        // Camera mounting
        public double CAMERA_TILT_ANGLE_DEGREES = 20.0; // Camera tilted on ramp
        public double CAMERA_TILT_ANGLE_RADIANS = Math.toRadians(CAMERA_TILT_ANGLE_DEGREES);

        // Camera settings
        public int CAMERA_WIDTH = 640;
        public int CAMERA_HEIGHT = 480;
        public int EXPOSURE_MS = 32;
        public int GAIN = 320;
        public int FOCUS_LENGTH = 50; // For medium distance AprilTag detection

        // Vision Processing Configuration
        public boolean DRAW_AXES = true;
        public boolean DRAW_CUBE_PROJECTION = true;
        public boolean DRAW_TAG_OUTLINE = true;

        // AprilTag settings
        private int desiredTagId = -1; // -1 = any tag
        public double LENS_INTRINSIC_FX = 622.001;
        public double LENS_INTRINSIC_FY = 622.001;
        public double LENS_INTRINSIC_CX = 319.803;
        public double LENS_INTRINSIC_CY = 241.251;
        public int DECIMATION = 2; // Speed optimization
    }

    public static VisionSubsystem.Params PARAMS = new VisionSubsystem.Params();

    // ==================== HARDWARE COMPONENTS ====================

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private AprilTagDetection currentTarget = null;
    private boolean isInitialized = false;

    // ==================== CONSTRUCTOR ====================

    /**
     * Create a VisionSubsystem with default parameters
     */
    public VisionSubsystem() {
        // Use default values
    }

    // ==================== INITIALIZATION ====================

    /**
     * Initialize the vision system with camera and AprilTag processor
     * 
     * @param hardwareMap The robot's hardware map
     * @return true if initialization successful
     */
    public boolean init(HardwareMap hardwareMap) {
        try {
            // Create AprilTag processor
            aprilTagProcessor = new AprilTagProcessor.Builder()
                    .setDrawAxes(PARAMS.DRAW_AXES)
                    .setDrawCubeProjection(PARAMS.DRAW_CUBE_PROJECTION)
                    .setDrawTagOutline(PARAMS.DRAW_TAG_OUTLINE)
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .setLensIntrinsics(PARAMS.LENS_INTRINSIC_FX, PARAMS.LENS_INTRINSIC_FY, PARAMS.LENS_INTRINSIC_CX, PARAMS.LENS_INTRINSIC_CY)
                    .build();
            aprilTagProcessor.setDecimation(PARAMS.DECIMATION);

            // Create vision portal with webcam
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(PARAMS.CAMERA_WIDTH, PARAMS.CAMERA_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTagProcessor)
                    .build();

            // Configure camera settings
            configureCamera();

            isInitialized = true;
            return true;

        } catch (Exception e) {
            isInitialized = false;
            return false;
        }
    }

    /**
     * Configure camera exposure, gain, and focus for optimal AprilTag detection
     */
    private void configureCamera() {
        if (visionPortal == null)
            return;

        try {
            // Wait for camera to start streaming
            while (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                Thread.sleep(20);
            }

            // Set manual exposure
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
                Thread.sleep(50);
            }
            exposureControl.setExposure((long) PARAMS.EXPOSURE_MS, TimeUnit.MILLISECONDS);
            Thread.sleep(20);

            // Set gain
            GainControl gainControl = visionPortal.getCameraControl(GainControl.class);
            gainControl.setGain(PARAMS.GAIN);
            Thread.sleep(20);

            // Set manual focus
            FocusControl focusControl = visionPortal.getCameraControl(FocusControl.class);
            if (focusControl != null && focusControl.getMode() != FocusControl.Mode.Fixed) {
                focusControl.setMode(FocusControl.Mode.Fixed);
                Thread.sleep(50);
                focusControl.setFocusLength(PARAMS.FOCUS_LENGTH);
                Thread.sleep(20);
            }

        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (Exception e) {
        }
    }

    // ==================== CONTROL METHODS ====================
    public void setDesiredTagId(int tagId) {
        this.PARAMS.desiredTagId = tagId;
    }

    // ==================== UPDATE METHODS ====================

    /**
     * Update target detection - call this in the main loop
     * Searches for AprilTags and updates the current target
     */
    public void update() {
        if (!isInitialized || aprilTagProcessor == null) {
            currentTarget = null;
            return;
        }

        // Get current detections
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        currentTarget = null;

        // Find desired tag
        for (AprilTagDetection detection : detections) {
            if (detection.metadata != null) {
                if (PARAMS.desiredTagId < 0 || detection.id == PARAMS.desiredTagId) {
                    currentTarget = detection;
                    break;
                }
            }
        }
    }

    // ==================== QUERY METHODS ====================

    /**
     * Check if a target is currently detected
     */
    public boolean hasTarget() {
        return currentTarget != null;
    }

    /**
     * Get the current detected target
     */
    public AprilTagDetection getTarget() {
        return currentTarget;
    }

    /**
     * Get the bearing (horizontal angle) to the target in degrees
     * Positive = target is to the right, negative = target is to the left
     */
    public double getTargetBearing() {
        return currentTarget != null ? currentTarget.ftcPose.bearing : 0.0;
    }

    /**
     * Get the distance to the target in inches
     */
    public double getTargetRange() {
        return currentTarget != null ? currentTarget.ftcPose.range : 0.0;
    }

    /**
     * Get the elevation angle to the target in degrees
     */
    public double getTargetElevation() {
        return currentTarget != null ? currentTarget.ftcPose.elevation : 0.0;
    }

    /**
     * Get the target's yaw (rotation) in degrees
     */
    public double getTargetYaw() {
        return currentTarget != null ? currentTarget.ftcPose.yaw : 0.0;
    }

    /**
     * Get the target's lateral offset (X position) in inches
     */
    public double getTargetX() {
        return currentTarget != null ? currentTarget.ftcPose.x : 0.0;
    }

    /**
     * Get the target's forward distance (Y position) in inches
     */
    public double getTargetY() {
        return currentTarget != null ? currentTarget.ftcPose.y : 0.0;
    }

    /**
     * Get the target's vertical offset (Z position) in inches
     */
    public double getTargetZ() {
        return currentTarget != null ? currentTarget.ftcPose.z : 0.0;
    }

    /**
     * Get the target's ID
     */
    public int getTargetId() {
        return currentTarget != null ? currentTarget.id : -1;
    }

    /**
     * Get the target's name
     */
    public String getTargetName() {
        if (currentTarget != null && currentTarget.metadata != null) {
            return currentTarget.metadata.name;
        }
        return "Unknown";
    }

    /**
     * Check if the vision system is initialized
     */
    public boolean isInitialized() {
        return isInitialized;
    }

    /**
     * Get the vision portal for external access (e.g., dashboard streaming)
     */
    public VisionPortal getVisionPortal() {
        return visionPortal;
    }

    // ==================== CLEANUP ====================

    /**
     * Stop camera streaming and release resources
     */
    public void close() {
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
