package org.firstinspires.ftc.teamcode.robots.nerdvana;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.AprilTagMethod;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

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

    public enum Status { OFF, SEARCHING, NO_TAG, ALIGNING, ON_TARGET, AT_LIMIT }

    private final AprilTagHelper camera;
    private final TurretStateMachine turretSM;
    private final Alliance alliance;
    private final String targetName;

    private final ElapsedTime sinceSeen = new ElapsedTime();
    private AprilTagDetection lastUsedFrame = null;
    private boolean everSeen = false;
    private Status status = Status.OFF;
    private double bearingDeg = Double.NaN, rangeIn = Double.NaN;
    private String seenName = "-";
    private int corrections = 0;

    public NerdTurretAligner(AprilTagHelper camera, TurretStateMachine turretSM, Alliance alliance) {
        this.camera = camera;
        this.turretSM = turretSM;
        this.alliance = alliance;
        this.targetName = alliance.name() + " SCORING";
    }

    /**
     * Call every loop. active = the align button is held (and not cancelled).
     * Always tracks the tag (for telemetry); only moves the turret while active.
     */
    public Status update(boolean active) {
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

        int target = turretSM.getCurrentPosition()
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
            if (!AprilTagMethod.name(d).startsWith(targetName)) continue;
            if (d instanceof AprilTagClusterDetection) return d;
            if (best == null) best = d;
        }
        return best;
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
