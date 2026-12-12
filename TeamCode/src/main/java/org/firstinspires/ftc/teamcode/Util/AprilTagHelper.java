package org.firstinspires.ftc.teamcode.Util;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

public class AprilTagHelper {

    public VisionPortal visionPortal;
    public AprilTagProcessor aprilTag;

    public AprilTagHelper(HardwareMap hardwareMap, String cameraName) {
        this(hardwareMap, cameraName, 640, 480);
    }

    public AprilTagHelper(HardwareMap hardwareMap, String cameraName, int width, int height) {
        // Create AprilTag processor configured for maximum detection sensitivity (decimation 1.0)
        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(578.272, 578.272, 402.145, 221.506)
                .build();

        // 1.0f decimation preserves 100% full resolution for maximum quad detection
        aprilTag.setDecimation(1.0f);

        // Resolve WebcamName with fallbacks for trailing spaces or default webcam names
        WebcamName webcam = resolveWebcam(hardwareMap, cameraName);

        if (webcam != null) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(width, height))
                    .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                    .setAutoStopLiveView(false)
                    .addProcessor(aprilTag)
                    .build();

            // Explicitly enable processor on VisionPortal
            visionPortal.setProcessorEnabled(aprilTag, true);
        }
    }

    /** As above, with custom resolution and lens calibration parameters. */
    public AprilTagHelper(HardwareMap hardwareMap, String cameraName, int width, int height,
                          double fx, double fy, double cx, double cy) {
        aprilTag = new AprilTagProcessor.Builder()
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .setLensIntrinsics(fx, fy, cx, cy)
                .build();

        aprilTag.setDecimation(1.0f);

        WebcamName webcam = resolveWebcam(hardwareMap, cameraName);

        if (webcam != null) {
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .setCameraResolution(new Size(width, height))
                    .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                    .setAutoStopLiveView(false)
                    .addProcessor(aprilTag)
                    .build();

            visionPortal.setProcessorEnabled(aprilTag, true);
        }
    }

    private static WebcamName resolveWebcam(HardwareMap hardwareMap, String cameraName) {
        if (hardwareMap == null) return null;

        if (cameraName != null && !cameraName.trim().isEmpty()) {
            try {
                return hardwareMap.get(WebcamName.class, cameraName.trim());
            } catch (Exception ignored) {}
        }

        try {
            return hardwareMap.get(WebcamName.class, "Webcam 1");
        } catch (Exception ignored) {}

        try {
            return hardwareMap.get(WebcamName.class, "Webcam");
        } catch (Exception ignored) {}

        List<WebcamName> webcams = hardwareMap.getAll(WebcamName.class);
        if (webcams != null && !webcams.isEmpty()) {
            return webcams.get(0);
        }

        return null;
    }

    /** Get the latest detections */
    public List<AprilTagDetection> getDetections() {
        if (aprilTag == null) {
            return null;
        }
        try {
            return aprilTag.getDetections();
        } catch (Exception e) {
            return null;
        }
    }

    /** Get the first detected tag (null if none) */
    public AprilTagDetection getFirstTag() {
        List<AprilTagDetection> detections = getDetections();
        if (detections != null && !detections.isEmpty()) {
            return detections.get(0);
        }
        return null;
    }

    /** Stop the vision portal (call when done) */
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}
