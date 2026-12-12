package org.firstinspires.ftc.teamcode.aProccedural;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.turret;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Auto_Flower;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Auto_Garden;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Backwards_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Forward_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Four_Plus_Eight_Tip_Two;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Left_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Max_Left_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Max_Right_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Min_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Power;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Right_Pos;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.AprilTagMethod;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * State Machine to control and test the Turret mechanism's positioning capabilities.
 * Dynamically enforces position limits set in Constants.java (turret_Max_Left_Pos & turret_Max_Right_Pos)
 * to prevent moving beyond max bounds.
 * Supports AprilTag cluster visual tracking and fallback field tracking to keep turret aimed at the Hive.
 */
public class TurretStateMachine {

    public enum State {
        FORWARD,
        LEFT,
        RIGHT,
        BACKWARD,
        TRACK_HIVE,
        CUSTOM_TARGET,
        MANUAL,
        GARDEN_AUTO,
        FLOWER_AUTO,
        FOUR_PLUS_EIGHT_TIP_TWO
    }

    // Default Center of the Field (Hive)
    public static final Vector2d HIVE_CENTER = new Vector2d(0, 0);

    // Ticks per radian calculated from calibrated 180 degree backward position (1400 ticks)
    public static final double TICKS_PER_RADIAN = 1400.0 / Math.PI;

    private State currentState = State.FORWARD;
    private int targetPosition = turret_Forward_Pos;
    private double power = turret_Power;
    private final int positionTolerance = 15;
    private double manualPower = 0.0;

    // Limits for this instance only (setLimits); null = the Constants.java limits
    private Integer minOverride = null, maxOverride = null;

    public TurretStateMachine() {
        if (turret != null) {
            if (Constants.autoRan) {
                // If Auto ran, preserve current physical turret position so it doesn't snap to 0
                this.targetPosition = turret.getCurrentPosition();
            }
            setTargetPosition(targetPosition);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turret.setPower(power);
        }
    }

    /**
     * Dynamically resolves the minimum (leftmost) encoder limit defined in Constants.java.
     */
    public static int getMinLimit() {
        return Math.min(turret_Max_Left_Pos, turret_Max_Right_Pos);
    }

    /**
     * Dynamically resolves the maximum (rightmost) encoder limit defined in Constants.java.
     */
    public static int getMaxLimit() {
        return Math.max(turret_Max_Left_Pos, turret_Max_Right_Pos);
    }

    /** Use these limits (ticks) instead of the Constants.java ones, for this instance only. */
    public void setLimits(int min, int max) {
        minOverride = min;
        maxOverride = max;
        setTargetPosition(targetPosition);
    }

    public int getActiveMinLimit() {
        return minOverride != null ? minOverride : getMinLimit();
    }

    public int getActiveMaxLimit() {
        return maxOverride != null ? maxOverride : getMaxLimit();
    }

    /**
     * Resolves the active Hive target coordinate based on alliance auto flags.
     * - If redAuto ran -> Constants.redHiveTarget (11, -13)
     * - If blueAuto ran -> Constants.blueHiveTarget (-11, 13)
     * - Otherwise -> Constants.defaultHiveTarget (0, 0)
     */
    public static Vector2d getActiveHiveTarget() {
        if (Constants.redAuto) {
            return Constants.redHiveTarget;
        } else if (Constants.blueAuto) {
            return Constants.blueHiveTarget;
        } else {
            return Constants.defaultHiveTarget;
        }
    }

    /**
     * Call inside OpMode loop() to update the turret motor outputs.
     */
    public void update() {
        if (turret == null) return;

        if (currentState == State.MANUAL) {
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            int currentPos = getCurrentPosition();
            int minLimit = getActiveMinLimit();
            int maxLimit = getActiveMaxLimit();

            // Safety limit check even in manual mode
            if (manualPower > 0 && currentPos >= maxLimit) {
                turret.setPower(0);
            } else if (manualPower < 0 && currentPos <= minLimit) {
                turret.setPower(0);
            } else {
                turret.setPower(manualPower);
            }
        } else {
            if (turret.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
                turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            }
            turret.setTargetPosition(targetPosition);
            turret.setPower(power);
        }
    }

    public void setState(State newState) {
        this.currentState = newState;
        switch (newState) {
            case FORWARD:
                setTargetPosition(turret_Forward_Pos);
                break;
            case LEFT:
                setTargetPosition(turret_Left_Pos);
                break;
            case RIGHT:
                setTargetPosition(turret_Right_Pos);
                break;
            case BACKWARD:
                setTargetPosition(turret_Backwards_Pos);
                break;
            case TRACK_HIVE:
                break;
            case GARDEN_AUTO:
                setTargetPosition(turret_Auto_Garden);
                break;
            case FLOWER_AUTO:
                setTargetPosition(turret_Auto_Flower);
                break;
            case FOUR_PLUS_EIGHT_TIP_TWO:
                setTargetPosition(turret_Four_Plus_Eight_Tip_Two);
                break;
            case CUSTOM_TARGET:
            case MANUAL:
                break;
        }
    }

    public State getState() {
        return currentState;
    }

    /**
     * Aligns the turret using live AprilTag cluster vision.
     * - If redAuto ran: tracks Red Alliance AprilTag cluster (IDs 30-37 or "RED").
     * - If blueAuto ran: tracks Blue Alliance AprilTag cluster (IDs 38-45 or "BLUE").
     * - If no auto ran: aligns directly to (0, 0).
     * @param aprilTagHelper AprilTag vision helper instance.
     * @param robotPose Current Pose2d for fallback localizer tracking if tag is temporarily out of view.
     */
    public void trackHiveAprilTag(AprilTagHelper aprilTagHelper, Pose2d robotPose) {
        boolean tagFound = false;

        if (aprilTagHelper != null && (Constants.redAuto || Constants.blueAuto)) {
            List<AprilTagDetection> detections = aprilTagHelper.getDetections();
            if (detections != null && !detections.isEmpty()) {
                AprilTagDetection targetTag = null;
                for (AprilTagDetection detection : detections) {
                    if (detection == null || detection.ftcPose == null) continue;

                    int tagId = -1;
                    if (detection instanceof AprilTagSingleDetection) {
                        tagId = ((AprilTagSingleDetection) detection).id;
                    }
                    String tagName = AprilTagMethod.name(detection);

                    if (Constants.redAuto) {
                        if ((tagId >= 30 && tagId <= 37) || tagName.toUpperCase().startsWith("RED")) {
                            targetTag = detection;
                            break;
                        }
                    } else if (Constants.blueAuto) {
                        if ((tagId >= 38 && tagId <= 45) || tagName.toUpperCase().startsWith("BLUE")) {
                            targetTag = detection;
                            break;
                        }
                    }
                }

                if (targetTag != null && targetTag.ftcPose != null) {
                    double bearingRad = Math.toRadians(targetTag.ftcPose.bearing);
                    int targetTicks = (int) Math.round(-bearingRad * TICKS_PER_RADIAN);
                    setTargetPosition(targetTicks);
                    this.currentState = State.TRACK_HIVE;
                    tagFound = true;
                }
            }
        }

        // Fallback logic if tag not currently visible or no auto ran
        if (!tagFound) {
            if (Constants.redAuto || Constants.blueAuto) {
                // Auto ran but tag temporarily out of view: use alliance pose target
                trackHive(robotPose);
            } else {
                // If NO auto ran, align directly to (0, 0)
                if (robotPose != null) {
                    trackTarget(robotPose.position.x, robotPose.position.y, robotPose.heading.toDouble(), 0, 0);
                } else {
                    setTargetPosition(0);
                    this.currentState = State.TRACK_HIVE;
                }
            }
        }
    }

    /**
     * Continuously tracks the target Hive relative to the robot's current pose using localizer coordinates.
     * Automatically applies alliance offset if redAuto or blueAuto ran.
     * @param robotPose Current Pose2d of the robot from RoadRunner or Localizer.
     */
    public void trackHive(Pose2d robotPose) {
        if (robotPose == null) return;
        Vector2d target = getActiveHiveTarget();
        trackTarget(robotPose.position.x, robotPose.position.y, robotPose.heading.toDouble(), target.x, target.y);
    }

    /**
     * Dynamically calculates target encoder ticks to point turret at a field coordinate (targetX, targetY).
     */
    public void trackTarget(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY) {
        double dx = targetX - robotX;
        double dy = targetY - robotY;

        // Angle from robot position to target on the global field (radians)
        double globalAngleToTarget = Math.atan2(dy, dx);

        // Relative angle the turret needs to turn relative to robot chassis (radians)
        double relativeAngleRad = globalAngleToTarget - robotHeadingRad;

        // Normalize relative angle to [-PI, PI]
        relativeAngleRad = Math.atan2(Math.sin(relativeAngleRad), Math.cos(relativeAngleRad));

        // Convert relative angle in radians to encoder target ticks.
        // Inverted (-relativeAngleRad) because physical motor encoder ticks decrease (negative) when turning LEFT.
        int targetTicks = (int) Math.round(-relativeAngleRad * TICKS_PER_RADIAN);

        // Apply position bounds dynamically from Constants.java
        setTargetPosition(targetTicks);
        this.currentState = State.TRACK_HIVE;
    }

    public void setTargetPosition(int pos) {
        // Enforce safety limits dynamically from Constants.java (turret_Max_Left_Pos & turret_Max_Right_Pos)
        int minLimit = getActiveMinLimit();
        int maxLimit = getActiveMaxLimit();
        this.targetPosition = Math.max(minLimit, Math.min(maxLimit, pos));

        if (currentState != State.MANUAL && currentState != State.FORWARD && currentState != State.LEFT
                && currentState != State.RIGHT && currentState != State.BACKWARD && currentState != State.TRACK_HIVE) {
            this.currentState = State.CUSTOM_TARGET;
        }
    }

    public void adjustTargetPosition(int delta) {
        setTargetPosition(this.targetPosition + delta);
    }

    public int getTargetPosition() {
        return targetPosition;
    }

    public int getCurrentPosition() {
        return turret != null ? turret.getCurrentPosition() : 0;
    }

    public double getPower() {
        return power;
    }

    public void setPower(double power) {
        this.power = power;
    }

    public void setManualPower(double manualPower) {
        this.currentState = State.MANUAL;
        this.manualPower = manualPower;
    }

    public boolean isAtTarget() {
        return Math.abs(getCurrentPosition() - targetPosition) <= positionTolerance;
    }

    public int getPositionError() {
        return targetPosition - getCurrentPosition();
    }
}
