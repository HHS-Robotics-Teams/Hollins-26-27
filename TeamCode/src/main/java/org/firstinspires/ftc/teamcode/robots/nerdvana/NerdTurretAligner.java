package org.firstinspires.ftc.teamcode.robots.nerdvana;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.AprilTagMethod;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.ArrayDeque;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

/**
 * Aims nerdvana's turret at the alliance's HIVE SCORING tag cluster, seen by a webcam MOUNTED ON THE TURRET.
 *
 * Because the camera turns with the turret, the tag's bearing IS the aim error: each new camera frame
 * moves the turret target by -bearing (converted to ticks, scaled by GAIN) and the bearing shrinks to 0.
 * Camera calibration errors only change how fast it converges, not where it stops.
 *
 * The aligner only sets the TurretStateMachine target (CUSTOM_TARGET), so the turret's safety limits
 * still apply and the op mode keeps calling turretSM.update() as usual. If the tag is lost the turret
 * holds where it is; it never searches on its own.
 *
 * Live-tunable in FTC Dashboard under "NerdTurretAligner".
 */
@Config
public final class NerdTurretAligner {
    /** Webcam name in the Control Hub robot config. */
    public static String CAMERA_NAME = "Webcam";
    /** Turret encoder ticks per degree. ~7.7 from the presets (Right +690 = 90 deg, Backwards -1375 = 180 deg). */
    public static double TICKS_PER_DEG = 7.7;
    /** Fraction of the measured error corrected per frame; below 1 to avoid overshoot from camera lag. */
    public static double GAIN = 0.8;
    /** Close enough: no new target when |error| is at most this. */
    public static double TOLERANCE_DEG = 1.0;
    /** Added to the bearing: aims the LAUNCHER, not the camera, at the tag (tune from test shots). */
    public static double AIM_OFFSET_DEG = 0.0;
    /**
     * Bearing is positive when the tag is LEFT of the camera; turret ticks are positive to the RIGHT
     * (TurretStateMachine Right preset +690). So -1. Flip to +1 if the turret turns away from the tag.
     */
    public static double DIRECTION = -1;
    /** Tag not seen for this long = lost (status NO TAG). */
    public static double LOST_MS = 300;

    /** The camera cable allows this much turret travel each way from straight ahead (cable in the middle). */
    public static double CABLE_LIMIT_DEG = 170;

    // Arducam OV9281 (serial UC762): the size, lens calibration and exposure that work on the UNO Q
    public static int CAMERA_WIDTH = 800, CAMERA_HEIGHT = 600;
    public static double CAMERA_FX = 695.05, CAMERA_FY = 697.55, CAMERA_CX = 438.70, CAMERA_CY = 301.31;
    public static int EXPOSURE_MS = 4;
    /** 1 = search the full picture. The SDK's default of 3 shrinks the HIVE tags (about 35 px wide at 65 in,
     *  and half that tall) below what it can find. */
    public static float DECIMATION = 1;

    /** Opens the turret camera. Throws if it is not in the config or cannot be opened. */
    public static AprilTagHelper openCamera(HardwareMap hardwareMap) {
        AprilTagHelper helper = new AprilTagHelper(hardwareMap, CAMERA_NAME, CAMERA_WIDTH, CAMERA_HEIGHT,
                CAMERA_FX, CAMERA_FY, CAMERA_CX, CAMERA_CY);
        helper.aprilTag.setDecimation(DECIMATION);
        return helper;
    }

    /** Opens the turret camera if it is in the config AND plugged into the Control Hub; otherwise null. */
    public static AprilTagHelper openCameraIfAttached(HardwareMap hardwareMap) {
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, CAMERA_NAME);
            return webcam != null && webcam.isAttached() ? openCamera(hardwareMap) : null;
        } catch (RuntimeException e) {
            RobotLog.ee("NerdTurretAligner", e, "turret camera not opened");
            return null;
        }
    }

    public static void limitTurretForCable(TurretStateMachine turretSM) {
        int ticks = (int) Math.round(CABLE_LIMIT_DEG * Math.abs(TICKS_PER_DEG));
        turretSM.setLimits(-ticks, ticks);
    }

    public enum Status { OFF, SEARCHING, NO_TAG, ALIGNING, ON_TARGET, AT_LIMIT }

    private final AprilTagHelper camera;
    private final TurretStateMachine turretSM;
    private final Alliance alliance;        // null = any alliance, SCORING or AUDIENCE side (practice)
    private final String targetName;

    // Recent turret positions {nanoTime, ticks}: a frame's bearing belongs to where the turret was when the
    // picture was taken (~0.1 s ago), not where it is now. Using "now" makes a moving turret overshoot.
    private static final long HISTORY_NS = 500_000_000L;
    private final ArrayDeque<long[]> history = new ArrayDeque<>();

    private final ElapsedTime sinceSeen = new ElapsedTime();
    private AprilTagDetection lastUsedFrame = null;
    private boolean cameraSet = false;
    private String cameraNote = "starting";
    private boolean everSeen = false;
    private Status status = Status.OFF;
    private double bearingDeg = Double.NaN, rangeIn = Double.NaN;
    private String seenName = "-";
    private int corrections = 0;

    public NerdTurretAligner(AprilTagHelper camera, TurretStateMachine turretSM, Alliance alliance) {
        this.camera = camera;
        this.turretSM = turretSM;
        this.alliance = alliance;
        this.targetName = alliance != null ? alliance.name() + " SCORING" : "any HIVE cluster";
    }

    /**
     * Call every loop. active = the align button is held (and not cancelled).
     * Always tracks the tag (for telemetry); only moves the turret while active.
     */
    public Status update(boolean active) {
        setUpCamera();
        long now = System.nanoTime();
        history.addLast(new long[]{now, turretSM.getCurrentPosition()});
        while (now - history.peekFirst()[0] > HISTORY_NS) history.removeFirst();

        AprilTagDetection tag = findTarget();
        if (tag != null) {
            sinceSeen.reset();
            everSeen = true;
            bearingDeg = tag.ftcPose.bearing;
            rangeIn = tag.ftcPose.range;
            seenName = AprilTagMethod.describe(tag);
        }
        boolean lost = !everSeen || sinceSeen.milliseconds() > LOST_MS;

        if (!active) {
            lastUsedFrame = null;
            status = Status.OFF;
            return status;
        }
        if (tag == null) {
            // Briefly missing: keep the last status. Lost: hold position.
            if (lost) status = everSeen ? Status.NO_TAG : Status.SEARCHING;
            return status;
        }
        if (tag == lastUsedFrame) return status;   // same camera frame as last loop: nothing new to act on
        lastUsedFrame = tag;

        double errorDeg = bearingDeg + AIM_OFFSET_DEG;
        if (Math.abs(errorDeg) <= TOLERANCE_DEG) {
            status = Status.ON_TARGET;
            return status;
        }

        int target = ticksAt(tag.frameAcquisitionNanoTime)
                + (int) Math.round(DIRECTION * errorDeg * TICKS_PER_DEG * GAIN);
        turretSM.setState(TurretStateMachine.State.CUSTOM_TARGET);
        turretSM.setTargetPosition(target);   // clamps to the turret limits
        corrections++;
        status = turretSM.getTargetPosition() != target ? Status.AT_LIMIT : Status.ALIGNING;
        return status;
    }

    /** The alliance's SCORING cluster in the latest frame (a whole cluster preferred over a single tag), or null. */
    private AprilTagDetection findTarget() {
        List<AprilTagDetection> detections = camera.getDetections();
        if (detections == null) return null;
        AprilTagDetection best = null;
        for (AprilTagDetection d : detections) {
            if (d == null || d.ftcPose == null) continue;
            String name = AprilTagMethod.name(d);
            if (alliance != null) {
                if (!name.startsWith(targetName)) continue;
            } else if (!name.startsWith("RED ") && !name.startsWith("BLUE ")) {
                continue;
            }
            // a whole cluster before a single tag, then the nearest
            boolean cluster = d instanceof AprilTagClusterDetection;
            boolean bestCluster = best instanceof AprilTagClusterDetection;
            if (best == null || (cluster && !bestCluster)
                    || (cluster == bestCluster && d.ftcPose.range < best.ftcPose.range)) best = d;
        }
        return best;
    }

    /** Once the camera streams: short fixed exposure, so tags don't blur or wash out. Called every loop; acts once. */
    public void setUpCamera() {
        if (cameraSet || camera.visionPortal == null
                || camera.visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        cameraSet = true;
        try {
            ExposureControl exposure = camera.visionPortal.getCameraControl(ExposureControl.class);
            boolean manual = exposure.setMode(ExposureControl.Mode.Manual);
            boolean set = exposure.setExposure(EXPOSURE_MS, TimeUnit.MILLISECONDS);
            cameraNote = manual && set ? "exposure " + EXPOSURE_MS + " ms" : "exposure NOT set";
        } catch (RuntimeException e) {
            cameraNote = "exposure NOT set: " + e.getMessage();
        }
    }

    /** One telemetry line: camera state, frame rate, exposure, and everything detected (wanted or not). */
    public String describeCamera() {
        if (camera.visionPortal == null) return "closed";
        StringBuilder seen = new StringBuilder();
        List<AprilTagDetection> detections = camera.getDetections();
        if (detections != null) for (AprilTagDetection d : detections) seen.append("  ").append(AprilTagMethod.describe(d));
        return String.format(Locale.US, "%s  %.0f fps  %s  sees:%s", camera.visionPortal.getCameraState(),
                camera.visionPortal.getFps(), cameraNote, seen.length() == 0 ? " nothing" : seen);
    }

    /** Turret ticks at a past time (nearest sample); the current position if there is none. */
    private int ticksAt(long nanoTime) {
        long bestGap = Long.MAX_VALUE;
        int ticks = turretSM.getCurrentPosition();
        for (long[] h : history) {
            long gap = Math.abs(h[0] - nanoTime);
            if (gap < bestGap) { bestGap = gap; ticks = (int) h[1]; }
        }
        return ticks;
    }

    public Status getStatus() { return status; }
    public Alliance getAlliance() { return alliance; }
    public String getTargetName() { return targetName; }
    /** Last seen bearing (deg, + = tag left of camera), NaN if never seen. */
    public double getBearingDeg() { return bearingDeg; }
    /** Last seen range (in), NaN if never seen. */
    public double getRangeIn() { return rangeIn; }
    public boolean isTagVisible() { return everSeen && sinceSeen.milliseconds() <= LOST_MS; }
    public double msSinceSeen() { return everSeen ? sinceSeen.milliseconds() : Double.NaN; }
    public String getSeenName() { return seenName; }
    public int getCorrections() { return corrections; }

    public void stop() { camera.stop(); }
}
