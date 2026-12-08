package org.firstinspires.ftc.teamcode.unoq;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.depollenator;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeLift;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.DePollenator_time;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.IntakeMove_time;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.spinUpTime;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Util.TeleOpDrive;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.LauncherStateMachine;
import org.firstinspires.ftc.teamcode.aProccedural.TurretStateMachine;
import org.firstinspires.ftc.teamcode.robots.nerdvana.Nerdvana;

import java.util.Locale;

/**
 * PRACTICE ONLY (not in meet builds). CompDriveV1 (nerdvana's competition TeleOp) plus the UNO Q
 * aiming the turret. The camera rides ON THE TURRET. Every V1 control is unchanged:
 *
 *   sticks: drive          D-pad: turret presets (also stops UNO Q tracking / learning)
 *   right trigger (hold): spin up, then fire      left trigger (hold): intake     B: reverse intake
 *   left bumper: intake lift toggle               right bumper: depollenator toggle
 *
 * Added (both buttons are free in V1):
 *   SQUARE / X: LEARN THE TURRET with the camera. Keep the robot STOPPED with the HIVE in view and
 *       "Auto-aim" on on the UNO Q page. The turret steps LEARN_STEP_TICKS each side of where it is,
 *       reads the UNO Q's target direction at each step, works out the turret's ticks per degree,
 *       then turns to center the HIVE. The result lasts until the robot app restarts (shown in telemetry:
 *       copy it into DEFAULT_TICKS_PER_DEG to keep it).
 *   DELTA / Y: toggle UNO Q TRACKING: the turret follows the UNO Q's target while it sends one.
 *
 * How the angles fit: the UNO Q sends an absolute heading target (the camera's heading at the frame
 * minus the bearing to the HIVE; FLAG_HEADING_TARGET). The camera is on the turret, so the robot
 * reports the CAMERA's heading (chassis IMU yaw + turret angle) as its heading, and turns the turret
 * to (target - chassis yaw). While learning it reports the chassis yaw only, so the target moves by
 * exactly the turret's turn between the two steps.
 *
 * Firing stays on the right trigger (the driver fires). The UNO Q's fire requests are shown, not acted on.
 * Config: nerdvana's V1 config plus the I2C device "UNO Q Vision" named "unoq" (and "imu" for yaw;
 * without it yaw is 0, fine while the robot is stopped).
 */
@Config
@TeleOp(name = "CompDriveV2UNO", group = "UNO Q")
public class CompDriveV2UNO extends OpMode {
    static final int MAX_COMMAND_AGE_MS = 300;

    /** Turret encoder ticks per degree, CCW (left) positive. The presets give about -7.64
     *  (back = -1375 ticks for 180 deg, left = -710 for about 90 deg). Learning replaces it. */
    public static double DEFAULT_TICKS_PER_DEG = -7.64;
    public static int LEARN_STEP_TICKS = 120;        // about 16 deg each side of where the turret is
    public static double SETTLE_SECONDS = 0.6;       // after the turret reaches a step, before sampling
    public static double SAMPLE_SECONDS = 0.6;       // averaging the UNO Q target at each step
    public static double STEP_TIMEOUT_SECONDS = 4.0; // a step that never settles / never sees the HIVE fails
    public static int TRACK_DEADBAND_TICKS = 3;      // ignore smaller target changes (less jitter)

    /** Learned this robot-app session (0 = not learned yet). */
    static double learnedTicksPerDeg = 0;

    private Input input;
    private LauncherStateMachine launcherSM;
    private TurretStateMachine turretSM;

    private boolean intakeLiftUp = false;
    private final ElapsedTime intakeLiftTimer = new ElapsedTime();
    private double intakeLiftTargetPower = 0.0;

    private boolean depollenatorExtended = false;
    private final ElapsedTime depollenatorTimer = new ElapsedTime();
    private double depollenatorTargetPower = 0.0;

    // --- UNO Q ---
    private UnoQLink link;
    private volatile boolean linkStopped = false;
    private IMU imu;
    private boolean tracking = false;
    private String trackNote = "off";

    private enum Learn { IDLE, MOVE_A, SAMPLE_A, MOVE_B, SAMPLE_B, CENTER, DONE, FAILED }
    private Learn learn = Learn.IDLE;
    private final ElapsedTime learnTimer = new ElapsedTime();
    private int learnStart, learnA, learnB;
    private double sumA, sumB;
    private int nA, nB;
    private double settledAt = -1;
    private String learnNote = "not learned (press SQUARE / X)";

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        input = new Input();
        launcherSM = new LauncherStateMachine();
        turretSM = new TurretStateMachine();

        depollenatorTimer.reset();
        intakeLiftTimer.reset();

        imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    Nerdvana.PARAMS.logoFacingDirection, Nerdvana.PARAMS.usbFacingDirection)));
            imu.resetYaw();
        }

        link = new UnoQLink(hardwareMap.get(UnoQ.class, "unoq"));
        link.state.opMode = UnoQRobotState.MODE_COMP_DRIVE_V2_UNO;
        link.start(() -> linkStopped);   // runs from init, so the UNO Q sees the robot before start
        if (learnedTicksPerDeg != 0) learnNote = String.format(Locale.US, "learned earlier: %.2f ticks/deg", learnedTicksPerDeg);
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        // Drivetrain controls
        TeleOpDrive.run(gamepad1.left_stick_y, -gamepad1.left_stick_x * 1, -gamepad1.right_stick_x);

        // --- Turret Preset Positions (D-Pad via TurretStateMachine); also stop the UNO Q ---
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
        if (preset) {
            tracking = false;
            trackNote = "off (D-pad)";
            if (learning()) { learn = Learn.FAILED; learnNote = "stopped by D-pad"; }
        }

        // --- UNO Q: learn (SQUARE / X), track (DELTA / Y) ---
        if (input.square_X.down() || input.x.down()) {
            tracking = false;
            startLearning();
        }
        if (input.delta_Y.down() || input.y.down()) {
            tracking = !tracking;
            trackNote = tracking ? "on" : "off";
            if (tracking && learning()) { learn = Learn.FAILED; learnNote = "stopped: tracking turned on"; }
        }

        double yawDeg = imu != null ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) : 0;
        UnoQCommand cmd = link.command();
        boolean haveTarget = cmd != null && cmd.isFresh(MAX_COMMAND_AGE_MS) && cmd.flag(UnoQCommand.FLAG_HEADING_TARGET);
        double ticksPerDeg = ticksPerDeg();

        if (learning()) {
            stepLearning(haveTarget ? cmd.turretTargetDeg : Double.NaN, yawDeg);
        } else if (tracking) {
            if (haveTarget) {
                int ticks = turretTicksFor(cmd.turretTargetDeg - yawDeg, ticksPerDeg);
                if (Math.abs(ticks - turretSM.getTargetPosition()) > TRACK_DEADBAND_TICKS) {
                    turretSM.setTargetPosition(ticks);
                }
                trackNote = String.format(Locale.US, "TRACKING  target %.1f deg on the turret", turretSM.getTargetPosition() / ticksPerDeg);
            } else {
                trackNote = "on, holding: no fresh UNO Q target (HIVE in view? Auto-aim on on the UNO Q page?)";
            }
        }

        // Keep Launcher state machine informed of active target position
        launcherSM.setTurretTargetPosition(turretSM.getTargetPosition());

        // --- Intake Lift Toggle (Square / X button) ---
        if (input.left_bumper.down()) {
            intakeLiftUp = !intakeLiftUp;
            intakeLiftTargetPower = intakeLiftUp ? 1.0 : -1.0;
            intakeLiftTimer.reset();
        }

        if (intakeLift != null) {
            if (intakeLiftTimer.seconds() < IntakeMove_time) {
                intakeLift.setPower(intakeLiftTargetPower);
            } else {
                intakeLift.setPower(0.0);
            }
        }

        // --- Depollenator Toggle (Delta / Y button) ---
        if (input.right_bumper.down() ) {
            depollenatorExtended = !depollenatorExtended;
            depollenatorTargetPower = depollenatorExtended ? 1.0 : -1.0;
            depollenatorTimer.reset();
        }

        if (depollenator != null) {
            if (depollenatorTimer.seconds() < DePollenator_time) {
                depollenator.setPower(depollenatorTargetPower);
            } else {
                depollenator.setPower(0.0);
            }
        }

        // --- Toggle Intake Direction ---
        if (input.circle_B.down() || input.b.down()) {
            launcherSM.toggleIntakeReversed();
        }

        // --- Mechanism State Machine Control ---
        boolean firing = input.right_trigger.held();
        if (firing) {
            // Right Trigger -> Spin up flywheel first, then feed/launch
            if (!launcherSM.isSpunUp()) {
                launcherSM.spinUp();
                spinUpTime.reset();
            } else {
                launcherSM.launch();
            }
        } else if (input.left_trigger.held()) {
            // Left Trigger -> Intake mode
            launcherSM.intake();
        } else {
            // Default -> Return to Idle state
            launcherSM.idle();
        }

        // --- Update State Machine Hardware Outputs ---
        turretSM.update();
        launcherSM.update();

        // --- Tell the UNO Q where the camera points ---
        double turretDeg = turretSM.getCurrentPosition() / ticksPerDeg;
        UnoQRobotState state = link.state;
        synchronized (state) {
            state.seq = (state.seq + 1) & 0xFFFF;
            // camera heading = chassis yaw + turret angle; chassis yaw only while learning (see class doc)
            state.headingRad = Math.toRadians(learning() ? yawDeg : wrap(yawDeg + turretDeg));
            state.flags = UnoQRobotState.TURRET_VALID | (firing ? UnoQRobotState.FIRE_ENABLED : 0);
            state.turretDeg = turretDeg;
            state.turretTargetDeg = turretSM.getTargetPosition() / ticksPerDeg;
        }

        // --- Driver Telemetry ---
        telemetry.addData("UNO Q tracking (Y)", trackNote);
        telemetry.addData("Turret learn (X)", learnNote);
        telemetry.addData("Turret", String.format(Locale.US, "%.1f deg (target %.1f)  %.2f ticks/deg %s  yaw %.1f%s",
                turretDeg, turretSM.getTargetPosition() / ticksPerDeg, ticksPerDeg,
                learnedTicksPerDeg != 0 ? "learned" : "default", yawDeg, imu == null ? " (no imu)" : ""));
        telemetry.addData("UNO Q command", UnoQLink.describe(cmd, MAX_COMMAND_AGE_MS));
        telemetry.addData("UNO Q link", link.describe());
        telemetry.addData("Launcher State", launcherSM.getState());
        telemetry.addData("Turret State", turretSM.getState());
        telemetry.addData("Spun Up", launcherSM.isSpunUp());
        telemetry.addData("Turret Target Pos", turretSM.getTargetPosition());
        telemetry.addData("Turret Current Pos", turretSM.getCurrentPosition());
        telemetry.addData("Turret Bounds", "[%d to %d]", TurretStateMachine.TURRET_MIN_LIMIT, TurretStateMachine.TURRET_MAX_LIMIT);
        telemetry.addData("Intake Lift Up", intakeLiftUp);
        telemetry.addData("Intake Lift Power", intakeLift != null ? intakeLift.getPower() : 0);
        telemetry.addData("Depollenator Extended", depollenatorExtended);
        telemetry.addData("Depollenator Power", depollenator != null ? depollenator.getPower() : 0);
        telemetry.addData("Intake Reversed", launcherSM.isIntakeReversed());
        telemetry.addData("Launcher Velocity", launcher.getVelocity());
        telemetry.addData("Spin up Timer", spinUpTime.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        linkStopped = true;
    }

    // ---------------- turret learning ----------------

    private boolean learning() {
        return learn != Learn.IDLE && learn != Learn.DONE && learn != Learn.FAILED;
    }

    private void startLearning() {
        learnStart = turretSM.getCurrentPosition();
        // step to both sides, kept inside the turret limits
        learnA = clampTicks(learnStart - LEARN_STEP_TICKS);
        learnB = clampTicks(learnA + 2 * LEARN_STEP_TICKS);
        learnA = clampTicks(learnB - 2 * LEARN_STEP_TICKS);
        sumA = sumB = 0;
        nA = nB = 0;
        moveTo(Learn.MOVE_A, learnA);
        learnNote = "step 1: moving";
    }

    private void moveTo(Learn next, int ticks) {
        turretSM.setTargetPosition(ticks);
        learn = next;
        settledAt = -1;
        learnTimer.reset();
    }

    /** One loop of learning. target = the UNO Q's heading target (deg), NaN when there is none fresh. */
    private void stepLearning(double target, double yawDeg) {
        if (learnTimer.seconds() > STEP_TIMEOUT_SECONDS + SETTLE_SECONDS + SAMPLE_SECONDS) {
            learnNote = "FAILED at " + learn + ": no fresh UNO Q target (HIVE in view? Auto-aim on?) or turret not reaching its step";
            learn = Learn.FAILED;
            turretSM.setTargetPosition(learnStart);
            return;
        }
        switch (learn) {
            case MOVE_A:
            case MOVE_B:
            case CENTER:
                if (!turretSM.isAtTarget()) { settledAt = -1; return; }
                if (settledAt < 0) settledAt = learnTimer.seconds();
                if (learnTimer.seconds() - settledAt < SETTLE_SECONDS) return;
                if (learn == Learn.CENTER) {
                    learn = Learn.DONE;
                    learnNote = String.format(Locale.US, "DONE: %.2f ticks/deg, HIVE centered at %d ticks (%.1f deg)",
                            learnedTicksPerDeg, turretSM.getCurrentPosition(), turretSM.getCurrentPosition() / learnedTicksPerDeg);
                    return;
                }
                learn = learn == Learn.MOVE_A ? Learn.SAMPLE_A : Learn.SAMPLE_B;
                learnTimer.reset();
                learnNote = learn == Learn.SAMPLE_A ? "step 1: reading the UNO Q" : "step 2: reading the UNO Q";
                return;
            case SAMPLE_A:
            case SAMPLE_B:
                if (!Double.isNaN(target)) {
                    if (learn == Learn.SAMPLE_A) { sumA += target; nA++; } else { sumB += target; nB++; }
                }
                if (learnTimer.seconds() < SAMPLE_SECONDS || (learn == Learn.SAMPLE_A ? nA : nB) == 0) return;
                if (learn == Learn.SAMPLE_A) {
                    moveTo(Learn.MOVE_B, learnB);
                    learnNote = "step 2: moving";
                    return;
                }
                finishLearning(yawDeg);
                return;
            default:
        }
    }

    /**
     * With the chassis still and its yaw reported as the heading, the UNO Q's target is
     * g = T - ticks / k (T = direction to the HIVE, k = ticks per CCW degree), so
     * k = -(B - A) / (gB - gA), and the turret centers the HIVE at ticks = k * (T - yaw).
     */
    private void finishLearning(double yawDeg) {
        double gA = sumA / nA, gB = sumB / nB;
        double dg = wrap(gB - gA);
        if (Math.abs(dg) < 3) {
            learn = Learn.FAILED;
            learnNote = String.format(Locale.US, "FAILED: the target moved only %.1f deg for %d ticks", dg, learnB - learnA);
            turretSM.setTargetPosition(learnStart);
            return;
        }
        double k = -(learnB - learnA) / dg;
        if (Math.abs(k) < 2 || Math.abs(k) > 30) {
            learn = Learn.FAILED;
            learnNote = String.format(Locale.US, "FAILED: %.2f ticks/deg is not believable (target %.1f -> %.1f)", k, gA, gB);
            turretSM.setTargetPosition(learnStart);
            return;
        }
        learnedTicksPerDeg = k;
        double hive = wrap((gA + learnA / k + gB + learnB / k) / 2);   // T, the HIVE's direction
        moveTo(Learn.CENTER, turretTicksFor(hive - yawDeg, k));
        learnNote = String.format(Locale.US, "centering: %.2f ticks/deg", k);
    }

    // ---------------- helpers ----------------

    private double ticksPerDeg() {
        return learnedTicksPerDeg != 0 ? learnedTicksPerDeg : DEFAULT_TICKS_PER_DEG;
    }

    /** Turret ticks for a turret angle (deg, CCW+): of angle, angle +/- 360, the one inside the limits
     *  that is closest to where the turret is now; clamped when none is inside. */
    private int turretTicksFor(double turretDeg, double ticksPerDeg) {
        int now = turretSM.getCurrentPosition();
        int best = clampTicks((int) Math.round(wrap(turretDeg) * ticksPerDeg));
        boolean bestInside = false;
        for (int turns = -1; turns <= 1; turns++) {
            int t = (int) Math.round((wrap(turretDeg) + 360 * turns) * ticksPerDeg);
            boolean inside = t == clampTicks(t);
            if (inside && (!bestInside || Math.abs(t - now) < Math.abs(best - now))) {
                best = t;
                bestInside = true;
            }
        }
        return best;
    }

    private static int clampTicks(int t) {
        return Math.max(TurretStateMachine.TURRET_MIN_LIMIT, Math.min(TurretStateMachine.TURRET_MAX_LIMIT, t));
    }

    /** Angle in degrees wrapped to (-180, 180]. */
    static double wrap(double deg) {
        double a = deg % 360;
        if (a > 180) a -= 360;
        if (a <= -180) a += 360;
        return a;
    }
}
