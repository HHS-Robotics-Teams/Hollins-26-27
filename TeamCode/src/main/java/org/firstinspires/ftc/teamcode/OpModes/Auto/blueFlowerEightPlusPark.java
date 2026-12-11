package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static org.firstinspires.ftc.teamcode.aProccedural.Constants.autoRan;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.auto_init;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.blue_Auto_Ran;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous(name = "Blue Flower Side 4+8+Park", group = "Blue")
public class blueFlowerEightPlusPark extends OpMode {

    public enum AutoState {
        WAIT_FOR_APRILTAG,
        LAUNCH_INITIAL,
        MOVE_TO_FLOWER,
        LAUNCH_SECOND,
        MOVE_TO_PARK,
        COMPLETE
    }

    private AutoState autoState = AutoState.WAIT_FOR_APRILTAG;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;
    private AprilTagHelper aprilTagHelper;

    private Action moveToFlowerAction;
    private Action moveToParkAction;

    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean aprilTagDetected = false;

    InstantAction runIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.INTAKE);
    });
    InstantAction offIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.IDLE);
    });

    @Override
    public void init() {
        auto_init();
        Components.initComponents(hardwareMap);
        reset_Motors();

        Components.operateIntakeLift(true);

        // Try initializing AprilTag webcam processor
        try {
            aprilTagHelper = new AprilTagHelper(hardwareMap, "Webcam");
        } catch (Exception e) {
            aprilTagHelper = null;
        }

        // Blue Flower Side Start Pose (-62, -14, 0 degrees)
        Pose2d startPose = new Pose2d(-62, -14, Math.toRadians(180));
        drive = new MecanumDrive(hardwareMap, startPose);

        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        turretSM.setState(TurretStateMachine.State.FORWARD);

        // --- Trajectories ---
        // 1. Move to Blue Flower location & intake
        moveToFlowerAction = drive.actionBuilder(startPose)
                .afterDisp(0.1, runIntake)
                .splineToLinearHeading(new Pose2d(-24, 56, Math.toRadians(90)), Math.toRadians(140))
                .afterTime(1.0, offIntake)
                .build();

        // 2. Move to Blue Park location
        moveToParkAction = drive.actionBuilder(new Pose2d(-24, 56, Math.toRadians(90)))
                .splineToLinearHeading(new Pose2d(8, 60, Math.toRadians(45)), Math.toRadians(135))
                .build();
    }

    @Override
    public void start() {
        blue_Auto_Ran();
        matchTimer.reset();
        autoState = AutoState.WAIT_FOR_APRILTAG;
    }

    @Override
    public void loop() {
        // Continuously update localizer pose estimate
        if (drive != null) {
            drive.updatePoseEstimate();
            if (drive.localizer != null) {
                Constants.autoEndPose = drive.localizer.getPose();
            }
        }

        // Global 20-second match timeout check: if 20s elapsed and tag/hive has not been tipped/detected, immediately park
        if (matchTimer.seconds() >= 20.0 && autoState != AutoState.MOVE_TO_PARK && autoState != AutoState.COMPLETE) {
            autoState = AutoState.MOVE_TO_PARK;
        }

        TelemetryPacket packet = new TelemetryPacket();

        switch (autoState) {
            case WAIT_FOR_APRILTAG:
                // Check for Blue Audience AprilTag detection (IDs 38-41)
                if (aprilTagHelper != null) {
                    List<AprilTagDetection> detections = aprilTagHelper.getDetections();
                    if (detections != null && !detections.isEmpty()) {
                        for (AprilTagDetection detection : detections) {
                            if (detection instanceof org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection) {
                                int id = ((org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection) detection).id;
                                if (id >= 38 && id <= 41) {
                                    aprilTagDetected = true;
                                    break;
                                }
                            } else {
                                aprilTagDetected = true;
                                break;
                            }
                        }
                    }
                }

                // Strictly proceed when AprilTag is detected
                if (aprilTagDetected || aprilTagHelper == null) {
                    autoState = AutoState.LAUNCH_INITIAL;
                    turretSM.setState(TurretStateMachine.State.GARDEN_AUTO);
                    launcherSM.startVolleySequence();
                    Components.operateIntakeLift(false);
                }
                break;

            case LAUNCH_INITIAL:
                launcherSM.update();
                turretSM.update();

                if (!launcherSM.isVolleySequenceActive()) {
                    autoState = AutoState.MOVE_TO_FLOWER;
                }
                break;

            case MOVE_TO_FLOWER:
                turretSM.update();
                launcherSM.update();
                turretSM.setState(TurretStateMachine.State.FLOWER_AUTO);
                Components.operateIntakeLift(true);

                boolean isDrivingToFlower = moveToFlowerAction.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToFlower) {
                    autoState = AutoState.LAUNCH_SECOND;
                    turretSM.setState(TurretStateMachine.State.FOUR_PLUS_EIGHT_TIP_TWO);
                    Components.operateIntakeLift(true);
                    Components.operateDepollenator(true);
                    launcherSM.startVolleySequence(1440.0);
                }
                break;

            case LAUNCH_SECOND:
                launcherSM.update();
                turretSM.update();

                if (!launcherSM.isVolleySequenceActive()) {
                    autoState = AutoState.MOVE_TO_PARK;
                }
                break;

            case MOVE_TO_PARK:
                turretSM.update();
                launcherSM.update();

                boolean isDrivingToPark = moveToParkAction.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToPark) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                launcherSM.idle();
                Components.operateIntakeLift(true);
                Components.operateDepollenator(false);
                launcherSM.update();
                turretSM.update();
                break;
        }

        // --- Telemetry Diagnostics ---
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Match Time", "%.1f / 20.0s", matchTimer.seconds());
        telemetry.addData("AprilTag Detected", aprilTagDetected);
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret Position", turretSM.getCurrentPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (aprilTagHelper != null) {
            aprilTagHelper.stop();
        }
        if (drive != null) {
            drive.updatePoseEstimate();
            if (drive.localizer != null) {
                Constants.autoEndPose = drive.localizer.getPose();
            }
        }
    }
}
