package org.firstinspires.ftc.teamcode.OpModes.Prototyping;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.conveyor;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.counterRoller;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.intake_Power;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launch_Threshold;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_Launching_Velocity;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_kD;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_kF;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_kI;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.launcher_kP;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.PIDFController;

/**
 * Self-Tuning PIDF & 4-Ball Test Suite for FTC Flywheel Launcher.
 * Features:
 * 1. Automatic kF, kP, kD calibration via step response measuring max velocity and acceleration.
 * 2. 4-Ball Test Routine measuring RPM drop and recovery time per ball, with auto-adjustment of kP/kD.
 */
@Disabled
@TeleOp(name = "Self-Tuning Flywheel & 4-Ball Test", group = "Tuning")
public class FlywheelAutoTuner extends OpMode {

    public enum TunerState {
        IDLE,
        CALIBRATING_KF,
        CALIBRATING_KP,
        RUNNING_4_BALL_TEST,
        COMPLETE
    }

    private TunerState tunerState = TunerState.IDLE;

    private Input input;
    private PIDFController pidf;

    // Active Tuned Values
    private double tuning_kP;
    private double tuning_kI;
    private double tuning_kD;
    private double tuning_kF;
    private double targetVelocity = 1500;

    // Auto-Tuner & Test Timers
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime ballTimer = new ElapsedTime();

    // Calibration Results
    private double measuredMaxVelocity = 0;
    private double riseTimeSeconds = 0;

    // 4-Ball Test Metrics
    private int ballsFed = 0;
    private double maxRpmDrop = 0;
    private double lastRecoveryTime = 0;
    private double averageRecoveryTime = 0;
    private int recoveryCount = 0;
    private double minVelocityDuringBall = 0;
    private boolean ballInLauncher = false;

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

        input = new Input();

        tuning_kP = launcher_kP;
        tuning_kI = launcher_kI;
        tuning_kD = launcher_kD;
        tuning_kF = launcher_kF;
        targetVelocity = launcher_Launching_Velocity;

        pidf = new PIDFController(tuning_kP, tuning_kI, tuning_kD, tuning_kF);
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        double currentVelocity = launcher.getVelocity();

        // --- Controls ---
        // Press A / Cross -> Start Self-Tuning Calibration (kF & kP estimation)
        if (input.cross_A.down() || input.a.down()) {
            startSelfTuning();
        }

        // Press X / Square or Right Bumper -> Run 4-Ball Test Sequence
        if (input.square_X.down() || input.x.down() || input.right_bumper.down()) {
            start4BallTest();
        }

        // Press Y / Delta -> Save tuned parameters into Constants memory
        if (input.delta_Y.down() || input.y.down()) {
            launcher_kP = tuning_kP;
            launcher_kI = tuning_kI;
            launcher_kD = tuning_kD;
            launcher_kF = tuning_kF;
            launcher_Launching_Velocity = targetVelocity;
        }

        // --- State Machine Execution ---
        switch (tunerState) {
            case IDLE:
                launcher.setPower(0);
                intakeFront.setPower(0);
                conveyor.setPower(0);
                if (counterRoller != null) counterRoller.setPower(0);
                break;

            case CALIBRATING_KF:
                // Step 1: Run motor at 100% power to measure true maximum velocity
                launcher.setPower(1.0);
                if (stateTimer.seconds() > 0.5) {
                    measuredMaxVelocity = Math.max(measuredMaxVelocity, currentVelocity);
                }

                if (stateTimer.seconds() >= 1.5) {
                    if (measuredMaxVelocity > 100) {
                        tuning_kF = 1.0 / measuredMaxVelocity; // Ideal feedforward gain
                    }
                    stateTimer.reset();
                    tunerState = TunerState.CALIBRATING_KP;
                }
                break;

            case CALIBRATING_KP:
                // Step 2: Measure step response to target velocity
                pidf.setPIDF(tuning_kP, tuning_kI, tuning_kD, tuning_kF);
                double calcPower = pidf.calculate(targetVelocity, currentVelocity);
                launcher.setPower(calcPower);

                // Measure rise time (time to reach 90% target velocity)
                if (currentVelocity >= targetVelocity * 0.9 && riseTimeSeconds == 0) {
                    riseTimeSeconds = stateTimer.seconds();
                }

                if (stateTimer.seconds() >= 2.0) {
                    // Estimate kP based on error velocity gap
                    double velError = Math.abs(targetVelocity - currentVelocity);
                    if (velError > 50) {
                        tuning_kP = Math.max(0.001, (1.0 - tuning_kF * targetVelocity) / velError);
                        tuning_kD = tuning_kP * 0.05;
                    }
                    tunerState = TunerState.COMPLETE;
                }
                break;

            case RUNNING_4_BALL_TEST:
                // Step 3: Run flywheel and feed 4 balls sequentially
                pidf.setPIDF(tuning_kP, tuning_kI, tuning_kD, tuning_kF);
                double pwr = pidf.calculate(targetVelocity, currentVelocity);
                launcher.setPower(pwr);
                if (counterRoller != null) counterRoller.setPower(1.0);

                // Wait for spun up velocity stability before feeding next ball
                boolean velocityReady = Math.abs(targetVelocity - currentVelocity) <= launch_Threshold;

                if (velocityReady && !ballInLauncher && ballsFed < 4) {
                    ballInLauncher = true;
                    ballTimer.reset();
                    minVelocityDuringBall = currentVelocity;
                }

                if (ballInLauncher) {
                    // Feed ball into flywheel
                    intakeFront.setPower(intake_Power);
                    conveyor.setPower(intake_Power);

                    minVelocityDuringBall = Math.min(minVelocityDuringBall, currentVelocity);

                    // Track RPM drop
                    double drop = targetVelocity - minVelocityDuringBall;
                    maxRpmDrop = Math.max(maxRpmDrop, drop);

                    // Detect ball passed through when velocity recovers back near target
                    if (ballTimer.seconds() > 0.2 && Math.abs(targetVelocity - currentVelocity) <= launch_Threshold) {
                        lastRecoveryTime = ballTimer.seconds();
                        averageRecoveryTime = ((averageRecoveryTime * recoveryCount) + lastRecoveryTime) / (recoveryCount + 1);
                        recoveryCount++;
                        ballsFed++;
                        ballInLauncher = false;
                        intakeFront.setPower(0);
                        conveyor.setPower(0);
                    }
                }

                // If 4 balls fed or timeout reached, evaluate and auto-adjust tuning
                if (ballsFed >= 4 || stateTimer.seconds() >= 8.0) {
                    intakeFront.setPower(0);
                    conveyor.setPower(0);

                    // Auto-adjust tuning based on 4-ball test performance:
                    // If max RPM drop was > 10% target or recovery took long, increase kP & kD
                    if (maxRpmDrop > targetVelocity * 0.10 || averageRecoveryTime > 0.35) {
                        tuning_kP += 0.0005;
                        tuning_kD += 0.00002;
                    }

                    tunerState = TunerState.COMPLETE;
                }
                break;

            case COMPLETE:
                // Keep flywheel running at target velocity for review
                pidf.setPIDF(tuning_kP, tuning_kI, tuning_kD, tuning_kF);
                double holdPwr = pidf.calculate(targetVelocity, currentVelocity);
                launcher.setPower(holdPwr);
                intakeFront.setPower(0);
                conveyor.setPower(0);
                break;
        }

        // --- Driver Station Telemetry Diagnostics ---
        telemetry.addData("Tuner State", tunerState);
        telemetry.addData("Target Velocity", "%.1f ticks/s", targetVelocity);
        telemetry.addData("Actual Velocity", "%.1f ticks/s", currentVelocity);
        telemetry.addData("Velocity Error", "%.1f ticks/s", targetVelocity - currentVelocity);

        telemetry.addLine();
        telemetry.addData("=== SELF-TUNING PARAMETERS ===", "");
        telemetry.addData("kP", "%.6f", tuning_kP);
        telemetry.addData("kI", "%.6f", tuning_kI);
        telemetry.addData("kD", "%.6f", tuning_kD);
        telemetry.addData("kF", "%.6f", tuning_kF);
        telemetry.addData("Measured Max Velocity", "%.1f ticks/s", measuredMaxVelocity);
        telemetry.addData("Estimated Rise Time", "%.3f s", riseTimeSeconds);

        telemetry.addLine();
        telemetry.addData("=== 4-BALL TEST RESULTS ===", "");
        telemetry.addData("Balls Fed", "%d / 4", ballsFed);
        telemetry.addData("Max RPM Drop", "%.1f ticks/s (%.1f%%)", maxRpmDrop, (maxRpmDrop / targetVelocity) * 100);
        telemetry.addData("Last Recovery Time", "%.3f s", lastRecoveryTime);
        telemetry.addData("Avg Recovery Time", "%.3f s", averageRecoveryTime);

        telemetry.addLine();
        telemetry.addData("=== CONTROLS ===", "");
        telemetry.addData("Start Auto-Tuning", "A / Cross");
        telemetry.addData("Run 4-Ball Test", "X / Square or Right Bumper");
        telemetry.addData("Save to Constants", "Y / Delta");
        telemetry.update();
    }

    private void startSelfTuning() {
        tunerState = TunerState.CALIBRATING_KF;
        measuredMaxVelocity = 0;
        riseTimeSeconds = 0;
        stateTimer.reset();
        pidf.reset();
    }

    private void start4BallTest() {
        tunerState = TunerState.RUNNING_4_BALL_TEST;
        ballsFed = 0;
        maxRpmDrop = 0;
        lastRecoveryTime = 0;
        averageRecoveryTime = 0;
        recoveryCount = 0;
        ballInLauncher = false;
        stateTimer.reset();
        ballTimer.reset();
        pidf.reset();
    }
}
