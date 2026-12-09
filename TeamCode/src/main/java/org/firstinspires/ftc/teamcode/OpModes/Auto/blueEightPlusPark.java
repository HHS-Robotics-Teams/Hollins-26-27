package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;

@Autonomous(name = "Blue Garden Side 4+8+Park", group = "Blue")
public class blueEightPlusPark extends OpMode {

    public enum AutoState {
        LAUNCH_INITIAL,
        MOVE_TO_GARDEN,
        MOVE_TO_LAUNCH_2,
        LAUNCH_SECOND,
        MOVE_TO_PARK,
        COMPLETE
    }

    private AutoState autoState = AutoState.LAUNCH_INITIAL;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;

    private Action moveToGarden;
    private Action moveToLaunch2;
    private Action moveToParkAction;

    InstantAction runIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.INTAKE);
    });
    InstantAction offIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.IDLE);
    });

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        Pose2d startPose = new Pose2d(-62, 14, Math.toRadians(0));
        drive = new MecanumDrive(hardwareMap, startPose);

        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        turretSM.setState(TurretStateMachine.State.FORWARD);

        // --- RoadRunner 1.0 Action Trajectories ---
        // 1. Move from start pose to garden & intake
        moveToGarden = drive.actionBuilder(startPose)
                .lineToX(-55)
                .turnTo(Math.toRadians(95))
                .afterDisp(0.1, runIntake)
                .lineToY(35)
                .lineToY(47)
                .afterTime(5, offIntake)
                .build();

        // 2. Move to Launch 2 position (Spline to 64, 14 with 180 deg heading)
        moveToLaunch2 = drive.actionBuilder(new Pose2d(-55, 47, Math.toRadians(95)))
                .lineToYLinearHeading(48,Math.toRadians(95))
                //.lineToX(62)
                .splineToLinearHeading(new Pose2d(48, 5, Math.toRadians(-10)),Math.toRadians(200))
                .build();

        // 3. Move to Park location
//        moveToParkAction = drive.actionBuilder(new Pose2d(64, 14, Math.toRadians(180)))
//                .lineToX(48.0)
//                .build();
    }

    @Override
    public void start() {
        autoState = AutoState.LAUNCH_INITIAL;
        launcherSM.startVolleySequence();
    }

    @Override
    public void loop() {
        TelemetryPacket packet = new TelemetryPacket();

        switch (autoState) {
            case LAUNCH_INITIAL:
                launcherSM.update();
                turretSM.update();

                // Advance when initial launch volley sequence finishes
                if (!launcherSM.isVolleySequenceActive()) {
                    autoState = AutoState.MOVE_TO_GARDEN;
                }
                break;

            case MOVE_TO_GARDEN:
                turretSM.update();
                launcherSM.update();

                boolean isDrivingToGarden = moveToGarden.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToGarden) {
                    autoState = AutoState.MOVE_TO_LAUNCH_2;
                }
                break;

            case MOVE_TO_LAUNCH_2:
                turretSM.update();
                launcherSM.update();
                turretSM.setState(TurretStateMachine.State.BACKWARD);

                boolean isDrivingToLaunch2 = moveToLaunch2.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToLaunch2) {
                    autoState = AutoState.LAUNCH_SECOND;
                    launcherSM.startVolleySequence();
                }
                break;

            case LAUNCH_SECOND:
                launcherSM.update();
                turretSM.update();
                // Advance when second launch volley sequence finishes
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
                launcherSM.update();
                turretSM.update();
                break;
        }

        // --- Diagnostics Telemetry ---
        telemetry.addData("Auto State", autoState);
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret Position", turretSM.getCurrentPosition());
        telemetry.update();
    }
}
