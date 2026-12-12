package org.firstinspires.ftc.teamcode.OpModes.Prototyping;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.conveyor;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.counterRoller;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.PIDFController;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Records the launcher flywheel and compares two ways of controlling its speed. Changes nothing in Constants.
 *
 *   STACKED (what CompDriveV1 does): the motor is in RUN_USING_ENCODER, so setPower() is a speed request to
 *       the hub's own velocity control, and the Constants PIDF runs on top of that.
 *   SINGLE: the motor is in RUN_WITHOUT_ENCODER, so setPower() is plain power; one controller
 *       (feedforward scaled for battery voltage, plus P). Feedforward from the 2026-12-08 RAMP.
 *
 * Controls (PS4 / Xbox). The wheel, and with R2 the balls, really launch: keep clear.
 *   CROSS / A      SPIN run: idle 2 s, launch speed 5 s, idle 1.5 s, stop
 *   TRIANGLE / Y   HOLD run: idle 1.5 s, then launch speed up to 30 s, for feeding balls
 *   R2 (hold)      feed balls; like a real launch, only while the wheel is at speed
 *   D-PAD LEFT / RIGHT   launch speed -20 / +20 ticks/s (any time; this op mode only, Constants is not changed)
 *   D-PAD UP       RAMP run: fixed powers, measures the SINGLE feedforward (no balls)
 *   SQUARE / X     switch STACKED / SINGLE (while stopped)
 *   CIRCLE / B     STOP the run
 *
 * Each run is saved on the Control Hub as /sdcard/FIRST/launcher-logs/*.csv and graphed on FTC Dashboard.
 */
@Disabled
@Config
@TeleOp(name = "Launcher PID Test", group = "Tuning")
public class LauncherPidTest extends OpMode {
    /** SINGLE: power = (S_KS + S_KV * target) * S_REF_VOLTS / battery + S_KP * error */
    public static double S_KS = 0.034;
    public static double S_KV = 0.00040;
    public static double S_KP = 0.002;
    public static double S_REF_VOLTS = 12.5;

    static final double MAX_VELOCITY = 2400;      // ticks/s: abort above this
    static final double SPEED_STEP = 20, MIN_LAUNCH = 800, MAX_LAUNCH = 2000;   // ticks/s; the hub reads speed in steps of 20
    static final double STALL_SECONDS = 1.5;      // powered but not turning for this long: abort
    static final double[] RAMP_POWERS = {0.3, 0.4, 0.5, 0.6, 0.7};
    static final double RAMP_STEP_SECONDS = 3.0;
    static final double HOLD_MAX_SECONDS = 30.0;

    private enum Method { STACKED, SINGLE }
    private enum Run { OFF, SPIN, HOLD, RAMP }

    private Input input;
    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private PIDFController pidf;

    private Method method = Method.STACKED;
    private Run run = Run.OFF;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime voltsTimer = new ElapsedTime();
    private final ElapsedTime turningTimer = new ElapsedTime();
    private double volts = 12.5;
    private double launchVelocity = Constants.launcher_Launching_Velocity;

    private final List<String> rows = new ArrayList<>();
    private int runNumber = 0;
    private String result = "no run yet", saved = "-";

    // results of the launch-speed part of a run
    private double launchStart, atSpeedSince, spinUpSeconds, maxVelocity, steadySum, steadySqSum;
    private int steadyCount;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        Components.initComponents(hardwareMap);   // leaves the turret unpowered
        battery = hardwareMap.voltageSensor.iterator().next();
        input = new Input();
        pidf = new PIDFController(Constants.launcher_kP, Constants.launcher_kI, Constants.launcher_kD, Constants.launcher_kF);
        telemetry.addLine("The launcher will spin: keep hands clear.");
        telemetry.addLine("CROSS/A spin   TRIANGLE/Y hold   D-PAD UP ramp");
        telemetry.addLine("SQUARE/X method   CIRCLE/B STOP   R2 feed");
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        input.pollGamepad(gamepad1);
        boolean pairing = gamepad1.start || gamepad1.options;   // OPTIONS + CROSS pairs the gamepad: not a start

        if (input.b.down() || input.circle_B.down()) {
            if (run != Run.OFF) endRun("stopped");
        } else if (run == Run.OFF && !pairing) {
            if (input.a.down() || input.cross_A.down()) startRun(Run.SPIN);
            else if (input.y.down() || input.delta_Y.down()) startRun(Run.HOLD);
            else if (input.dpad_up.down()) startRun(Run.RAMP);
            else if (input.x.down() || input.square_X.down()) {
                method = method == Method.STACKED ? Method.SINGLE : Method.STACKED;
            }
        }

        if (input.dpad_right.down()) launchVelocity = Math.min(MAX_LAUNCH, launchVelocity + SPEED_STEP);
        if (input.dpad_left.down()) launchVelocity = Math.max(MIN_LAUNCH, launchVelocity - SPEED_STEP);

        if (voltsTimer.seconds() > 0.1) {
            volts = Math.max(8, battery.getVoltage());
            voltsTimer.reset();
        }
        double velocity = launcher.getVelocity();
        if (run != Run.OFF) stepRun(velocity);

        telemetry.addData("Method (SQUARE/X)", run == Run.RAMP ? "RAMP (plain power)" : method);
        telemetry.addData("Run", run == Run.OFF ? "OFF" : String.format(Locale.US, "%s  %.1f s  (CIRCLE/B stops)", run, runTimer.seconds()));
        telemetry.addData("Launch speed (D-pad L/R)", "%.0f ticks/s  (Constants: %.0f)", launchVelocity, Constants.launcher_Launching_Velocity);
        telemetry.addData("Velocity", "%.0f ticks/s", velocity);
        telemetry.addData("Battery", "%.2f V", volts);
        telemetry.addData("Result", result);
        telemetry.addData("Saved", saved);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (run != Run.OFF) endRun("op mode stopped");
    }

    private void startRun(Run r) {
        run = r;
        runNumber++;
        rows.clear();
        pidf = new PIDFController(Constants.launcher_kP, Constants.launcher_kI, Constants.launcher_kD, Constants.launcher_kF);
        boolean encoderMode = r != Run.RAMP && method == Method.STACKED;
        launcher.setMode(encoderMode ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchStart = -1;
        atSpeedSince = -1;
        spinUpSeconds = -1;
        maxVelocity = steadySum = steadySqSum = 0;
        steadyCount = 0;
        result = "running";
        runTimer.reset();
        turningTimer.reset();
    }

    private void stepRun(double velocity) {
        double t = runTimer.seconds();
        double target = 0, power;
        boolean launching = false;

        if (run == Run.RAMP) {
            int step = (int) (t / RAMP_STEP_SECONDS);
            if (step >= RAMP_POWERS.length) { endRun("done"); return; }
            power = RAMP_POWERS[step];
        } else {
            double idleEnd = run == Run.SPIN ? 2.0 : 1.5;
            double launchEnd = run == Run.SPIN ? 7.0 : idleEnd + HOLD_MAX_SECONDS;
            double end = run == Run.SPIN ? 8.5 : launchEnd;
            if (t >= end) { endRun("done"); return; }
            launching = t >= idleEnd && t < launchEnd;
            target = launching ? launchVelocity : Constants.launcher_Idle_Velocity;
            if (method == Method.STACKED) {
                power = pidf.calculate(target, velocity);
            } else {
                power = (S_KS + S_KV * target) * S_REF_VOLTS / volts + S_KP * (target - velocity);
                power = Math.max(0, Math.min(1, power));
            }
        }

        // safety: overspeed, or powered without the encoder turning
        if (velocity > MAX_VELOCITY) { endRun("ABORTED: too fast, " + Math.round(velocity)); return; }
        if (Math.abs(velocity) > 40 || power < 0.2) turningTimer.reset();
        if (turningTimer.seconds() > STALL_SECONDS) { endRun("ABORTED: powered but not turning (encoder?)"); return; }

        boolean atSpeed = launching && Math.abs(velocity - target) <= Constants.launch_Threshold;
        boolean feed = atSpeed && gamepad1.right_trigger > 0.3;
        launcher.setPower(power);
        counterRoller.setPower(launching || run == Run.RAMP ? 1.0 : 0);
        intakeFront.setPower(feed ? Constants.intake_Power : 0);
        conveyor.setPower(feed ? Constants.intake_Power : 0);

        if (launching) {
            if (launchStart < 0) launchStart = t;
            maxVelocity = Math.max(maxVelocity, velocity);
            if (!atSpeed) atSpeedSince = -1;
            else if (atSpeedSince < 0) atSpeedSince = t;
            // at speed = inside the threshold and still there 0.25 s later
            if (spinUpSeconds < 0 && atSpeedSince >= 0 && t - atSpeedSince >= 0.25) spinUpSeconds = atSpeedSince - launchStart;
            if (t - launchStart >= 3) {
                steadySum += velocity;
                steadySqSum += velocity * velocity;
                steadyCount++;
            }
        }

        rows.add(String.format(Locale.US, "%.4f,%.0f,%.0f,%.4f,%.2f,%d,%d", t, target, velocity, power, volts,
                launching ? 1 : 0, feed ? 1 : 0));

        TelemetryPacket packet = new TelemetryPacket(false);
        packet.put("target", target);
        packet.put("velocity", velocity);
        packet.put("power x1000", power * 1000);
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    private void endRun(String why) {
        launcher.setPower(0);
        counterRoller.setPower(0);
        intakeFront.setPower(0);
        conveyor.setPower(0);
        Run ended = run;
        run = Run.OFF;

        if (ended == Run.RAMP) {
            result = "RAMP " + why;
        } else {
            String steady = "";
            if (steadyCount > 0) {
                double mean = steadySum / steadyCount;
                double sd = Math.sqrt(Math.max(0, steadySqSum / steadyCount - mean * mean));
                steady = String.format(Locale.US, "  steady %.0f +/- %.0f", mean, sd);
            }
            result = String.format(Locale.US, "%s %s %s: target %.0f  at speed %s  peak %.0f%s", method, ended, why, launchVelocity,
                    spinUpSeconds < 0 ? "never" : String.format(Locale.US, "%.2f s", spinUpSeconds), maxVelocity, steady);
        }
        save(ended);
    }

    private void save(Run ended) {
        File dir = new File(AppUtil.FIRST_FOLDER, "launcher-logs");
        String name = String.format(Locale.US, "launcher_%d_%02d_%s_%s.csv", System.currentTimeMillis() / 1000, runNumber,
                ended, ended == Run.RAMP ? "POWER" : method.toString());
        dir.mkdirs();
        try (FileWriter w = new FileWriter(new File(dir, name))) {
            w.write("# " + result + "\n");
            w.write(String.format(Locale.US, "# constants kP %.6f kI %.6f kD %.6f kF %.6f  single kS %.4f kV %.6f kP %.5f ref %.2f V\n",
                    Constants.launcher_kP, Constants.launcher_kI, Constants.launcher_kD, Constants.launcher_kF,
                    S_KS, S_KV, S_KP, S_REF_VOLTS));
            w.write("t_s,target,velocity,power,volts,launching,feed\n");
            for (String row : rows) w.write(row + "\n");
            saved = name;
        } catch (IOException e) {
            saved = "NOT SAVED: " + e.getMessage();
        }
    }
}
