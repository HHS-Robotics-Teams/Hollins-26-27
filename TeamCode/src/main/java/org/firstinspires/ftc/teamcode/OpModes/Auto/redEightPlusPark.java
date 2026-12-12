package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static org.firstinspires.ftc.teamcode.aProccedural.Constants.auto_init;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.red_Auto_Ran;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.AccelConstraint;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.InstantAction;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.VelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;

@Autonomous(name = "Red Garden Side 4+8+Park", group = "Red")
public class redEightPlusPark extends OpMode {

    public enum AutoState {
        LAUNCH_INITIAL,
        MOVE_TO_GARDEN,
        MOVE_TO_LAUNCH_2,
        LAUNCH_SECOND,
        MOVE_TO_FLOWER,
        MOVE_TO_LAUNCH_3,
        LAUNCH_THIRD,
        MOVE_TO_PARK,
        COMPLETE
    }

    private AutoState autoState = AutoState.LAUNCH_INITIAL;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;

    private Action moveToGarden;
    private Action moveToLaunch2;
    private Action moveToFlower;
    private Action moveToLaunch3;
    private Action moveToParkAction;

    InstantAction runIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.INTAKE);
    });
    InstantAction offIntake = new InstantAction(() -> {
        launcherSM.setState(LauncherStateMachine.State.IDLE);
    });
    InstantAction depollenatorUp = new InstantAction(() -> {
        Components.operateDepollenator(false);
    });

    @Override
    public void init() {
        auto_init();
        Components.initComponents(hardwareMap);
        reset_Motors();

        Components.operateIntakeLift(true);

        // Mirrored Red Alliance Start Pose (62, -14, 180 degrees)
        Pose2d startPose = new Pose2d(62, -14, Math.toRadians(180));
        drive = new MecanumDrive(hardwareMap, startPose);

        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        turretSM.setState(TurretStateMachine.State.FORWARD);

        // --- RoadRunner 1.0 Action Trajectories (Mirrored Red Alliance Coordinates) ---
        VelConstraint slowVel = new TranslationalVelConstraint(10.0);
        AccelConstraint slowAccel = new ProfileAccelConstraint(-20.0, 20.0);

        // 1. Move from start pose to garden & intake
        moveToGarden = drive.actionBuilder(startPose)
                .lineToX(50, slowVel, slowAccel)
                .turnTo(Math.toRadians(-85))
                .afterDisp(0.1, runIntake)
                .lineToY(-45, slowVel, slowAccel)
                .lineToY(-48, slowVel, slowAccel)
                .lineToY(-54, slowVel, slowAccel)
                .build();

        // 2. Move to Launch 2 position
        moveToLaunch2 = drive.actionBuilder(new Pose2d(55, -47, Math.toRadians(-85)))
                .lineToYLinearHeading(-44, Math.toRadians(-173))
                .setTangent(Math.toRadians(180))
                .splineToLinearHeading(new Pose2d(-27, -18, Math.toRadians(175)), Math.toRadians(130))
                .build();

        // 3. Move back to Flower and intake balls
        moveToFlower = drive.actionBuilder(new Pose2d(-27, -18, Math.toRadians(175)))
                .afterDisp(0.1, runIntake)
                .lineToX(-34)
                .afterTime(1.0, offIntake)
                .build();

        // 4. Move from Flower back to Launch 3 position (commented matching Blue)
//        moveToLaunch3 = drive.actionBuilder(new Pose2d(-30, -13, Math.toRadians(-90)))
//                .splineToLinearHeading(new Pose2d(-27, -13, Math.toRadians(-170)), Math.toRadians(140))
//                .build();

        // 5. Move to Park location
        moveToParkAction = drive.actionBuilder(new Pose2d(-34, -13, Math.toRadians(175)))
                .afterDisp(0, depollenatorUp)
                .setTangent(0)
                .splineToLinearHeading(new Pose2d(-10, -48, Math.toRadians(-135)), Math.toRadians(-90))
                .build();
    }

    @Override
    public void start() {
        autoState = AutoState.LAUNCH_INITIAL;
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
                turretSM.setState(TurretStateMachine.State.FOUR_PLUS_EIGHT_TIP_TWO);
                Components.operateIntakeLift(true);
                Components.operateDepollenator(true);

                boolean isDrivingToLaunch2 = moveToLaunch2.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToLaunch2) {
                    autoState = AutoState.LAUNCH_SECOND;
                    launcherSM.startVolleySequence(1440.0); // Custom second launch velocity
                }
                break;

            case LAUNCH_SECOND:
                launcherSM.update();
                turretSM.update();

                // Advance when second launch volley sequence finishes
                if (!launcherSM.isVolleySequenceActive()) {
                    autoState = AutoState.MOVE_TO_FLOWER;
                }
                break;

            case MOVE_TO_FLOWER:
                turretSM.update();
                launcherSM.update();
                turretSM.setState(TurretStateMachine.State.FOUR_PLUS_EIGHT_TIP_TWO);
                Components.operateIntakeLift(true);

                boolean isDrivingToFlower = moveToFlower.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToFlower) {
                    autoState = AutoState.MOVE_TO_LAUNCH_3;
                }
                break;

            case MOVE_TO_LAUNCH_3:
                turretSM.update();
                launcherSM.update();
                Components.operateIntakeLift(true);
                turretSM.setState(TurretStateMachine.State.FOUR_PLUS_EIGHT_TIP_TWO);

                // boolean isDrivingToLaunch3 = moveToLaunch3.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

//                if (!isDrivingToLaunch3) {
//                    autoState = AutoState.LAUNCH_THIRD;
//                    launcherSM.startVolleySequence(1440.0);
//                }
//                break;

            case LAUNCH_THIRD:
                launcherSM.update();
                turretSM.update();

                // Advance when third launch volley sequence finishes
                if (!launcherSM.isVolleySequenceActive()) {
                    autoState = AutoState.MOVE_TO_PARK;
                }
                break;

            case MOVE_TO_PARK:
                turretSM.update();
                launcherSM.update();
                Components.operateDepollenator(false);
                turretSM.setState(TurretStateMachine.State.FORWARD);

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
