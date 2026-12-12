package org.firstinspires.ftc.teamcode.OpModes.Prototyping;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.blueAuto;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.calculateVelocityFromDistance;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_Far_Velocity;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_Mid_Velocity;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_Short_Velocity;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.redAuto;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.spinUpTime;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.AprilTagMethod;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;

/**
 * Interactive Live Tuner for 3-Preset Distance-Based Launcher Velocities (Short, Mid, Far).
 * Integrates AprilTag range detection and allows testing individual presets or dynamic distance firing.
 */

@TeleOp(name = "AprilTag Distance & 3-Velocity Tuner", group = "Tuning")
public class AprilTagLauncherTuner extends OpMode {

    public enum Param {
        SHORT_VEL,
        MID_VEL,
        FAR_VEL
    }

    private Param selectedParam = Param.MID_VEL;
    private final double[] stepSizes = {1.0, 5.0, 10.0, 25.0, 50.0, 100.0};
    private int stepIndex = 2; // Default step = 10.0 ticks/s

    private Input input;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private AprilTagHelper aprilTagHelper;

    // Active Tuned Velocities
    private double tuning_Short_Velocity;
    private double tuning_Mid_Velocity;
    private double tuning_Far_Velocity;

    // Vision Metrics
    private double detectedDistanceInches = -1;
    private double detectedBearingDegrees = 0;
    private String activeTagName = "None";
    private double liveCalculatedVelocity = 1500;

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        input = new Input();
        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        // Pull initial values from Constants
        tuning_Short_Velocity = launcher_Short_Velocity;
        tuning_Mid_Velocity = launcher_Mid_Velocity;
        tuning_Far_Velocity = launcher_Far_Velocity;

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
    public void loop() {
        input.pollGamepad(gamepad1);

        // Process AprilTag Distance & Bearing
        processAprilTagVision();

        // --- Parameter Selection & Tuning (D-Pad L/R and U/D) ---
        if (input.dpad_right.down()) {
            int next = (selectedParam.ordinal() + 1) % Param.values().length;
            selectedParam = Param.values()[next];
        } else if (input.dpad_left.down()) {
            int prev = (selectedParam.ordinal() - 1 + Param.values().length) % Param.values().length;
            selectedParam = Param.values()[prev];
        }

        if (input.right_bumper.down() && stepIndex < stepSizes.length - 1) {
            stepIndex++;
        } else if (input.left_bumper.down() && stepIndex > 0) {
            stepIndex--;
        }

        double currentStep = stepSizes[stepIndex];
        if (input.dpad_up.down()) {
            adjustParameter(selectedParam, currentStep);
        } else if (input.dpad_down.down()) {
            adjustParameter(selectedParam, -currentStep);
        }

        // --- Test Firing Buttons ---
        // Press X / Square -> Test-Fire Short Velocity Preset
        if (input.square_X.down() || input.x.down()) {
            launcher_Short_Velocity = tuning_Short_Velocity;
            launcherSM.startVolleySequence(tuning_Short_Velocity);
            spinUpTime.reset();
        }

        // Press A / Cross -> Test-Fire Mid Velocity Preset
        if (input.cross_A.down() || input.a.down()) {
            launcher_Mid_Velocity = tuning_Mid_Velocity;
            launcherSM.startVolleySequence(tuning_Mid_Velocity);
            spinUpTime.reset();
        }

        // Press B / Circle -> Test-Fire Far Velocity Preset
        if (input.circle_B.down() || input.b.down()) {
            launcher_Far_Velocity = tuning_Far_Velocity;
            launcherSM.startVolleySequence(tuning_Far_Velocity);
            spinUpTime.reset();
        }

        // Press Right Trigger -> Test-Fire Auto AprilTag Distance Velocity
        if (input.right_trigger.down()) {
            launcher_Short_Velocity = tuning_Short_Velocity;
            launcher_Mid_Velocity = tuning_Mid_Velocity;
            launcher_Far_Velocity = tuning_Far_Velocity;

            double targetVel = calculateVelocityFromDistance(detectedDistanceInches);
            launcherSM.startVolleySequence(targetVel);
            spinUpTime.reset();
        }

        // Press Y / Delta -> Save All Tuned Velocities to Constants Memory
        if (input.delta_Y.down() || input.y.down()) {
            launcher_Short_Velocity = tuning_Short_Velocity;
            launcher_Mid_Velocity = tuning_Mid_Velocity;
            launcher_Far_Velocity = tuning_Far_Velocity;
        }

        if (!launcherSM.isVolleySequenceActive()) {
            launcherSM.idle();
        }

        // Hardware Updates
        turretSM.update();
        launcherSM.update();

        // --- Telemetry Output ---
        telemetry.addData("=== APRILTAG VISION ===", "");
        telemetry.addData("Alliance Filter", redAuto ? "RED" : (blueAuto ? "BLUE" : "ALL / DEFAULT"));
        telemetry.addData("Detected Tag", activeTagName);
        telemetry.addData("Target Distance", detectedDistanceInches > 0 ? "%.2f in" : "No Tag Visible", detectedDistanceInches);
        telemetry.addData("Target Bearing", "%.1f deg", detectedBearingDegrees);
        telemetry.addData("Live Auto Velocity", "%.1f ticks/s", liveCalculatedVelocity);

        telemetry.addLine();
        telemetry.addData("=== TUNED VELOCITIES [D-Pad L/R Select | U/D Adjust] ===", "");
        telemetry.addData("Selected Parameter", selectedParam);
        telemetry.addData("Step Size [LB/RB]", "%.1f ticks/s", currentStep);
        telemetry.addData("Short Velocity [X / Square]", "%.1f ticks/s", tuning_Short_Velocity);
        telemetry.addData("Mid Velocity [A / Cross]", "%.1f ticks/s", tuning_Mid_Velocity);
        telemetry.addData("Far Velocity [B / Circle]", "%.1f ticks/s", tuning_Far_Velocity);

        telemetry.addLine();
        telemetry.addData("=== STATUS ===", "");
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Launcher RPM/Velocity", "%.1f ticks/s", launcher.getVelocity());
        telemetry.addData("Action Hints", "[Y] Save to Constants | [RT] Auto AprilTag Launch");
        telemetry.update();
    }

    private void processAprilTagVision() {
        if (aprilTagHelper == null) {
            detectedDistanceInches = -1;
            activeTagName = "Webcam Not Found";
            liveCalculatedVelocity = tuning_Mid_Velocity;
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

            launcher_Short_Velocity = tuning_Short_Velocity;
            launcher_Mid_Velocity = tuning_Mid_Velocity;
            launcher_Far_Velocity = tuning_Far_Velocity;

            liveCalculatedVelocity = calculateVelocityFromDistance(detectedDistanceInches);
        } else {
            detectedDistanceInches = -1;
            activeTagName = "None in View";
            liveCalculatedVelocity = tuning_Mid_Velocity;
        }
    }

    private void adjustParameter(Param param, double delta) {
        switch (param) {
            case SHORT_VEL:
                tuning_Short_Velocity = Math.max(0, tuning_Short_Velocity + delta);
                break;
            case MID_VEL:
                tuning_Mid_Velocity = Math.max(0, tuning_Mid_Velocity + delta);
                break;
            case FAR_VEL:
                tuning_Far_Velocity = Math.max(0, tuning_Far_Velocity + delta);
                break;
        }
    }

    @Override
    public void stop() {
        if (aprilTagHelper != null) {
            aprilTagHelper.stop();
        }
    }
}
