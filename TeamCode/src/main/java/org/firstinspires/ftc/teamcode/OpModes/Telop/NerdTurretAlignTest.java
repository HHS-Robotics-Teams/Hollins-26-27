package org.firstinspires.ftc.teamcode.OpModes.Telop;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.depollenatorLeft;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.depollenatorRight;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeLift;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.depollenatorleft_high;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.depollenatorleft_low;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.depollenatorright_high;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.depollenatorright_low;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.intake_high;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.intake_low;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.spinUpTime;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Util.AprilTagHelper;
import org.firstinspires.ftc.teamcode.Util.TeleOpDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.robots.nerdvana.NerdTurretAligner;

import java.util.Locale;

/**
 * CompDriveV1 plus camera turret align (nerdvana, webcam on the turret).
 *
 *   INIT:  X = BLUE, B = RED (default RED). Aims only at that alliance's SCORING cluster.
 *   Y (hold): auto-align the turret to the tag. Release to stop; a D-pad preset cancels it until Y is pressed again.
 *   Everything else is exactly CompDriveV1.
 *
 * Tuning (TICKS_PER_DEG, GAIN, DIRECTION, ...) is live in FTC Dashboard under "NerdTurretAligner".
 */
@Disabled
@TeleOp(name = "Nerd Turret Align Test", group = "Testing")
public class NerdTurretAlignTest extends OpMode {

    private Input input;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;
    private AprilTagHelper camera;
    private NerdTurretAligner aligner;

    private Alliance alliance = Alliance.RED;
    private boolean alignCancelled = false;

    private boolean intakeLiftUp;
    private boolean depollenatorExtended;

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        input = new Input();
        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();
        NerdTurretAligner.limitTurretForCable(turretSM);
        camera = NerdTurretAligner.openCamera(hardwareMap);
    }

    @Override
    public void init_loop() {
        input.pollGamepad(gamepad1);
        if (input.x.down() || input.square_X.down()) alliance = Alliance.BLUE;
        if (input.b.down() || input.circle_B.down()) alliance = Alliance.RED;

        telemetry.addData("Alliance", "%s  (X = BLUE, B = RED)", alliance);
        telemetry.addData("Aim at", alliance.name() + " SCORING");
        telemetry.addData("Camera", camera.visionPortal != null ? camera.visionPortal.getCameraState() : "closed");
        telemetry.addLine("Hold Y to align the turret to the tag.");
        telemetry.update();
    }

    @Override
    public void start() {
        intakeLiftUp = true;
        depollenatorExtended = true;
        aligner = new NerdTurretAligner(camera, turretSM, alliance);
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        // Drivetrain controls
        TeleOpDrive.run(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1, gamepad1.right_stick_x);

        // --- Turret Preset Positions (D-Pad via TurretStateMachine) ---
        boolean preset = true;
        if (input.dpad_up.down()) {
            turretSM.setState(TurretStateMachine.State.FORWARD);
        } else if (input.dpad_left.down()) {
            turretSM.setState(TurretStateMachine.State.LEFT);
        } else if (input.dpad_right.down()) {
            turretSM.setState(TurretStateMachine.State.RIGHT);
        } else if (input.dpad_down.down()) {
            turretSM.setState(TurretStateMachine.State.BACKWARD);
        } else {
            preset = false;
        }

        // --- Turret Align (hold Y). A preset cancels it until Y is released and pressed again. ---
        if (!input.y.held()) alignCancelled = false;
        else if (preset) alignCancelled = true;
        aligner.update(input.y.held() && !alignCancelled);

        // Keep Launcher state machine informed of active target position
        launcherSM.setTurretTargetPosition(turretSM.getTargetPosition());

        // --- Intake Lift Toggle (Left Bumper) ---
        if (input.left_bumper.down()) {
            intakeLiftUp = !intakeLiftUp;
        }

        if (intakeLift != null) {
            intakeLift.setPosition(intakeLiftUp ? intake_high : intake_low);
        }

        // --- Depollenator Toggle (Right Bumper) ---
        if (input.right_bumper.down()) {
            depollenatorExtended = !depollenatorExtended;
        }

        if (depollenatorLeft != null) {
            depollenatorLeft.setPosition(depollenatorExtended ? depollenatorleft_high : depollenatorleft_low);
        }
        if (depollenatorRight != null) {
            depollenatorRight.setPosition(depollenatorExtended ? depollenatorright_high : depollenatorright_low);
        }

        // --- Toggle Intake Direction ---
        if (input.circle_B.down() || input.b.down()) {
            launcherSM.toggleIntakeReversed();
        }

        // --- Mechanism State Machine Control (2-Volley Launch Sequence) ---
        if (input.right_trigger.down()) {
            launcherSM.startVolleySequence();
            spinUpTime.reset();
        } else if (input.left_trigger.held() && !launcherSM.isVolleySequenceActive()) {
            launcherSM.intake();
        } else if (!launcherSM.isVolleySequenceActive()) {
            launcherSM.idle();
        }

        // --- Update State Machine Hardware Outputs ---
        turretSM.update();
        launcherSM.update();

        // --- Align Telemetry ---
        telemetry.addData("Align (Y)", "%s%s", aligner.getStatus(), alignCancelled ? "  (cancelled by D-pad)" : "");
        telemetry.addData("Target", aligner.getTargetName());
        telemetry.addData("Tag", aligner.isTagVisible()
                ? String.format(Locale.US, "%s  bearing %.1f deg  range %.1f in",
                        aligner.getSeenName(), aligner.getBearingDeg(), aligner.getRangeIn())
                : "not visible");
        telemetry.addData("Corrections", aligner.getCorrections());

        // --- Driver Telemetry (as CompDriveV1) ---
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret State", turretSM.getState());
        telemetry.addData("Volley Sequence Active", launcherSM.isVolleySequenceActive());
        telemetry.addData("Spun Up", launcherSM.isSpunUp());
        telemetry.addData("Turret Target Pos", turretSM.getTargetPosition());
        telemetry.addData("Turret Current Pos", turretSM.getCurrentPosition());
        telemetry.addData("Turret Bounds", "[%d to %d]", turretSM.getActiveMinLimit(), turretSM.getActiveMaxLimit());
        telemetry.addData("Intake Lift High", intakeLiftUp);
        telemetry.addData("Depollenator Extended", depollenatorExtended);
        telemetry.addData("Intake Reversed", launcherSM.isIntakeReversed());
        telemetry.addData("Launcher Velocity", launcher.getVelocity());
        telemetry.addData("Spin up Timer", spinUpTime.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (camera != null) camera.stop();
    }
}
