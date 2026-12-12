package org.firstinspires.ftc.teamcode.OpModes.Telop;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.autoEndPose;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.blueAuto;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.calculateVelocityFromDistance;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.depollenatorExtended;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.intakeLiftUp;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_Launching_Velocity;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.redAuto;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.spinUpTime;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.AprilTagMethod;
import org.firstinspires.ftc.teamcode.Util.TeleOpDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

@TeleOp(name = "CompDriveV2 (AprilTag Auto-Velocity)", group = "TeleOp")
public class CompDriveV2 extends OpMode {

    private Input input;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;

    private AprilTagHelper aprilTagHelper;

    // AprilTag Target Range & Velocity Variables
    private double detectedDistanceInches = -1;
    private double detectedBearingDegrees = 0;
    private double calculatedTargetVelocity = launcher_Launching_Velocity;
    private String activeTagName = "None";
    private String rangePresetName = "DEFAULT";

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        input = new Input();
        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();
        drive = new MecanumDrive(hardwareMap, autoEndPose != null ? autoEndPose : new Pose2d(-62, 14, 0));

        // Initialize AprilTag vision processor
        try {
            aprilTagHelper = new AprilTagHelper(hardwareMap, "Webcam 1");
        } catch (Exception e) {
            try {
                aprilTagHelper = new AprilTagHelper(hardwareMap, "Webcam");
            } catch (Exception e2) {
                aprilTagHelper = null;
            }
        }
    }

    @Override
    public void start() {
        // Do not command intake lift or depollenator on start; preserve resting positions
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        // Update localizer pose estimate
        drive.updatePoseEstimate();

        // Drivetrain controls
        TeleOpDrive.run(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1, gamepad1.right_stick_x);

        // --- Process AprilTag Distance and Angle ---
        processAprilTagVision();

        // --- Turret Preset & Field Tracking Controls ---
        if (input.dpad_up.down()) {
            turretSM.setState(TurretStateMachine.State.FORWARD);
        } else if (input.dpad_left.down()) {
            turretSM.setState(TurretStateMachine.State.LEFT);
        } else if (input.dpad_right.down()) {
            turretSM.setState(TurretStateMachine.State.RIGHT);
        } else if (input.dpad_down.down()) {
            turretSM.setState(TurretStateMachine.State.BACKWARD);
        } else if (input.square_X.down() || input.x.down()) {
            turretSM.setState(TurretStateMachine.State.TRACK_HIVE);
        }

        // If in TRACK_HIVE state, continuously calculate angle to Hive using AprilTag cluster or pose fallback
        if (turretSM.getState() == TurretStateMachine.State.TRACK_HIVE) {
            turretSM.trackHiveAprilTag(aprilTagHelper, drive.localizer.getPose());
        }

        // Keep Launcher state machine informed of active turret target position
        launcherSM.setTurretTargetPosition(turretSM.getTargetPosition());

        // --- Intake Lift Toggle (Left Bumper) ---
        if (input.left_bumper.down()) {
            Components.toggleIntakeLift();
        }

        // --- Depollenator Toggle (Right Bumper) ---
        if (input.right_bumper.down()) {
            Components.toggleDepollenator();
        }

        // --- Toggle Intake Direction ---
        if (input.circle_B.down() || input.b.down()) {
            launcherSM.toggleIntakeReversed();
        }

        // --- Mechanism State Machine Control (AprilTag Auto Velocity Launching) ---
        if (input.right_trigger.down()) {
            // Triggers 2-volley launch sequence using AprilTag calculated target velocity
            launcherSM.startVolleySequence(calculatedTargetVelocity);
            spinUpTime.reset();
        } else if (input.left_trigger.held() && !launcherSM.isVolleySequenceActive()) {
            launcherSM.intake();
        } else if (!launcherSM.isVolleySequenceActive()) {
            launcherSM.idle();
        }

        // --- Update State Machine Hardware Outputs ---
        turretSM.update();
        launcherSM.update();

        // --- Driver Telemetry ---
        telemetry.addData("=== APRILTAG VISION ===", "");
        telemetry.addData("Alliance Filter", redAuto ? "RED ALLIANCE" : (blueAuto ? "BLUE ALLIANCE" : "ALL / DEFAULT"));
        telemetry.addData("Detected Tag", activeTagName);
        telemetry.addData("Target Distance", detectedDistanceInches > 0 ? "%.2f in" : "No Tag Visible", detectedDistanceInches);
        telemetry.addData("Target Bearing", "%.1f deg", detectedBearingDegrees);
        telemetry.addData("Target Velocity", "%.1f ticks/s (Preset: %s)", calculatedTargetVelocity, rangePresetName);

        telemetry.addLine();
        telemetry.addData("=== DRIVER STATUS ===", "");
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret State", turretSM.getState());
        telemetry.addData("Volley Sequence Active", launcherSM.isVolleySequenceActive());
        telemetry.addData("Spun Up", launcherSM.isSpunUp());
        telemetry.addData("Turret Target Pos", turretSM.getTargetPosition());
        telemetry.addData("Turret Current Pos", turretSM.getCurrentPosition());
        telemetry.addData("Intake Lift High", intakeLiftUp);
        telemetry.addData("Depollenator Extended", depollenatorExtended);
        telemetry.addData("Launcher Velocity", launcher.getVelocity());
        telemetry.addData("Spin up Timer", spinUpTime.seconds());
        telemetry.update();
    }

    private void processAprilTagVision() {
        if (aprilTagHelper == null) {
            detectedDistanceInches = -1;
            calculatedTargetVelocity = launcher_Launching_Velocity;
            activeTagName = "Webcam Not Found";
            rangePresetName = "DEFAULT";
            return;
        }

        List<AprilTagDetection> detections = aprilTagHelper.getDetections();
        AprilTagDetection selectedTag = null;

        if (detections != null && !detections.isEmpty()) {
            AprilTagDetection fallbackTag = null;
            for (AprilTagDetection detection : detections) {
                if (detection == null || detection.ftcPose == null) continue;

                if (fallbackTag == null) {
                    fallbackTag = detection;
                }

                int tagId = -1;
                if (detection instanceof AprilTagSingleDetection) {
                    tagId = ((AprilTagSingleDetection) detection).id;
                }

                String tagName = AprilTagMethod.name(detection);

                // Alliance AprilTag Filter using redAuto / blueAuto flags
                if (redAuto) {
                    if ((tagId >= 30 && tagId <= 37) || tagName.toUpperCase().startsWith("RED")) {
                        selectedTag = detection;
                        break;
                    }
                } else if (blueAuto) {
                    if ((tagId >= 38 && tagId <= 45) || tagName.toUpperCase().startsWith("BLUE")) {
                        selectedTag = detection;
                        break;
                    }
                } else {
                    selectedTag = detection;
                    break;
                }
            }

            if (selectedTag == null) {
                selectedTag = fallbackTag;
            }
        }

        if (selectedTag != null && selectedTag.ftcPose != null) {
            detectedDistanceInches = selectedTag.ftcPose.range;
            detectedBearingDegrees = selectedTag.ftcPose.bearing;
            activeTagName = AprilTagMethod.describe(selectedTag);

            // Calculate launcher velocity dynamically from range
            calculatedTargetVelocity = calculateVelocityFromDistance(detectedDistanceInches);

            if (detectedDistanceInches <= Constants.short_Distance_Threshold) {
                rangePresetName = "SHORT";
            } else if (detectedDistanceInches >= Constants.far_Distance_Threshold) {
                rangePresetName = "FAR";
            } else {
                rangePresetName = "MID";
            }
        } else {
            detectedDistanceInches = -1;
            calculatedTargetVelocity = launcher_Launching_Velocity;
            activeTagName = "None in View";
            rangePresetName = "DEFAULT";
        }
    }

    @Override
    public void stop() {
        if (aprilTagHelper != null) {
            aprilTagHelper.stop();
        }
    }
}
