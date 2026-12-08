package org.firstinspires.ftc.teamcode.OpModes.Auto;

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
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;

@Autonomous(name = "Blue Garden Side 4+8+Park", group = "Blue")
public class blueEightPlusPark extends OpMode {

    public enum AutoState {
        LAUNCH_INITIAL,
        MOVE_TO_INTAKE,
        INTAKE_BALLS,
        LAUNCH_SECOND,
        MOVE_TO_PARK,
        COMPLETE
    }

    private AutoState autoState = AutoState.LAUNCH_INITIAL;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private MecanumDrive drive;
    private Action moveToGarden;
    private Action moveToIntakeAction;
    private Action moveToParkAction;

    private final ElapsedTime intakeTimer = new ElapsedTime();
    private final double intakeDurationSeconds = 2.0;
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
        moveToGarden= drive.actionBuilder(startPose)
                .lineToX(-60)
                .turnTo(Math.toRadians(90))
                .lineToY(48)
                .afterDisp(0.1, runIntake)
                .lineToY(60)
                .afterDisp(0.1,offIntake)
                .build();
        // --- RoadRunner 1.0 Action Trajectories ---
        // 1. Move from start to intake location (24 inches forward)
        moveToIntakeAction = drive.actionBuilder(startPose)
                .lineToX(24.0)
                .build();

        // 2. Move from intake location to park (drive forward to 48 inches)
        moveToParkAction = drive.actionBuilder(new Pose2d(24.0, 0, Math.toRadians(0)))
                .lineToX(48.0)
                .build();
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
                    autoState = AutoState.MOVE_TO_INTAKE;
                }
                break;

            case MOVE_TO_INTAKE:
                turretSM.update();
                launcherSM.update();

                boolean isDrivingToIntake = moveToGarden.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);

                if (!isDrivingToIntake) {
                    autoState = AutoState.INTAKE_BALLS;
                    intakeTimer.reset();
                }
                break;

            case INTAKE_BALLS:
                launcherSM.intake();
                launcherSM.update();
                turretSM.update();

                if (intakeTimer.seconds() >= intakeDurationSeconds) {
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
        telemetry.addData("Intake Timer", "%.2fs / %.2fs", intakeTimer.seconds(), intakeDurationSeconds);
        telemetry.update();
    }
}
