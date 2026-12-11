package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static org.firstinspires.ftc.teamcode.aProccedural.Constants.autoRan;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.auto_init;import static org.firstinspires.ftc.teamcode.aProccedural.Constants.red_Auto_Ran;import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;

@Autonomous(name = "Red Garden Side 4+Move+Park", group = "Red")
public class redFourPlusPark extends OpMode {

    public enum AutoState {
        LAUNCH_BALLS,
        DRIVE_AND_PARK,
        COMPLETE
    }

    private AutoState autoState = AutoState.LAUNCH_BALLS;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;

    private Action moveAndParkAction;

    @Override
    public void init() {
        auto_init();
        Components.initComponents(hardwareMap);
        reset_Motors();

        Components.operateIntakeLift(true);

        Pose2d startPose = new Pose2d(62, -14, Math.toRadians(-180));
        drive = new MecanumDrive(hardwareMap, startPose);

        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        // Set initial turret state
        turretSM.setState(TurretStateMachine.State.FORWARD);

        // Build RoadRunner 1.0 Action Trajectory (Mirrored Red coordinates matching Blue 4+Move+Park)
        moveAndParkAction = drive.actionBuilder(startPose)
                .strafeTo(new Vector2d(52, -30))
                .splineTo(new Vector2d(-8, -62), Math.toRadians(-135))
                .build();
    }

    @Override
    public void start() {
        autoState = AutoState.LAUNCH_BALLS;
        turretSM.setState(TurretStateMachine.State.GARDEN_AUTO);
        launcherSM.startVolleySequence();
        Components.operateIntakeLift(false);
        red_Auto_Ran();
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

        switch (autoState) {
            case LAUNCH_BALLS:
                launcherSM.update();
                turretSM.update();

                // Once the 2-volley launcher sequence completes, move to RoadRunner driving stage
                if (!launcherSM.isVolleySequenceActive()) {
                    Components.operateIntakeLift(true);
                    autoState = AutoState.DRIVE_AND_PARK;
                }
                break;

            case DRIVE_AND_PARK:
                turretSM.update();
                launcherSM.update();
                turretSM.setState(TurretStateMachine.State.FORWARD);

                // Non-blocking RoadRunner 1.0 Action Execution inside loop()
                TelemetryPacket packet = new TelemetryPacket();
                boolean isRunning = moveAndParkAction.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                // When trajectory finishes execution, complete the auto
                if (!isRunning) {
                    autoState = AutoState.COMPLETE;
                }
                break;

            case COMPLETE:
                Components.operateIntakeLift(true);
                launcherSM.idle();
                launcherSM.update();
                turretSM.update();
                break;
        }

        // --- Diagnostics Telemetry ---
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret Position", turretSM.getCurrentPosition());
        if (drive != null && drive.localizer != null) {
            telemetry.addData("Saved Auto End Pose", "x: %.1f, y: %.1f, deg: %.1f",
                    Constants.autoEndPose.position.x,
                    Constants.autoEndPose.position.y,
                    Math.toDegrees(Constants.autoEndPose.heading.toDouble()));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) {
            drive.updatePoseEstimate();
            if (drive.localizer != null) {
                Constants.autoEndPose = drive.localizer.getPose();
            }
        }
    }
}
