package org.firstinspires.ftc.teamcode.OpModes.Telop;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.counterRoller;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftRear;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightRear;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.spindexer;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Constants;
import org.firstinspires.ftc.teamcode.aProccedural.Input;
import org.firstinspires.ftc.teamcode.aProccedural.PIDFController;

@TeleOp(name = "M2_Telop")
public class M2_Telop extends OpMode {

    enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCHING
    }
    private LaunchState launchState;

    // Variables
    private Input input;
    private DcMotorEx launcherEx;
    private PIDFController pidfController;

    // Launcher / Spindexer
    private double lowSpeed = 200;    // Low speed for IDLE
    private double adjustIncrement = 100;
    private double ticksPer360 = 537.7;

    // Intake
    private Boolean intakeReverse;
    private Boolean INTAKE_RUN;

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        input = new Input();

        spindexer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        
        launcherEx = (DcMotorEx) launcher;
        launcherEx.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pidfController = new PIDFController(Constants.launcher_kP, Constants.launcher_kI, Constants.launcher_kD, Constants.launcher_kF);

        launchState = LaunchState.IDLE;

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        // Drivetrain
        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        leftFront.setPower(y + x + rx);
        leftRear.setPower(y - x + rx);
        rightFront.setPower(y - x - rx);
        rightRear.setPower(y + x - rx);




        // Left Trigger: Intake only
        intakeReverse = input.a.held();
        if (input.left_trigger.down() && !intakeReverse) {
            intakeTest.setAllIntake(1);

        } else if (input.left_trigger.down() && intakeReverse) {
            intakeTest.setAllIntake(-1);
            spindexer.setPower(-1);
        }
        if (input.left_trigger.up()) {
            intakeTest.setAllIntake(0);
            spindexer.setPower(0);
        }

//        // Right Trigger: Intake + Spindexer
//        if (input.right_trigger.down() && !intakeReverse) {
//            intakeTest.setAllIntake(1);
//            spindexer.setPower(1);
//        } else if (input.right_trigger.down() && intakeReverse) {
//            intakeTest.setAllIntake(-1);
//            spindexer.setPower(-1);
//        }
//        if (input.right_trigger.up()) {
//            intakeTest.setAllIntake(0);
//            spindexer.setPower(0);
//        }

        // Adjust target velocity with bumpers
        if (input.left_bumper.down()) {
            LauncherTuneConfig.TARGET_VELOCITY -= adjustIncrement;
        }
        if (input.right_bumper.down()) {
            LauncherTuneConfig.TARGET_VELOCITY += adjustIncrement;
        }

        // Update PIDF coefficients from Constants file
        pidfController.setPIDF(Constants.launcher_kP, Constants.launcher_kI, Constants.launcher_kD, Constants.launcher_kF);
        double currentVelocity = launcherEx.getVelocity();

        // --- LAUNCHER STATE MACHINE WITH CUSTOM PIDF ---
        switch (launchState) {
            case IDLE:
                // Run launcher at low speed
                double idlePower = pidfController.calculate(lowSpeed, currentVelocity);
                launcherEx.setPower(idlePower);

                // Press X to start spinning up for launch
                if (input.x.down()) {
                    launchState = LaunchState.SPIN_UP;
                }
                break;

            case SPIN_UP:
                // Spin up launcher to target speed using custom PIDF
                double spinUpPower = pidfController.calculate(LauncherTuneConfig.TARGET_VELOCITY, currentVelocity);
                launcherEx.setPower(spinUpPower);

                telemetry.addData("Launcher Status", "Spinning up... Current: %.1f / Target: %.1f", currentVelocity, LauncherTuneConfig.TARGET_VELOCITY);

                // Do NOT move to LAUNCHING until up to speed (within 95% of target velocity)
                if (Math.abs(currentVelocity) >= Math.abs(LauncherTuneConfig.TARGET_VELOCITY) * 0.95) {
                    launchState = LaunchState.LAUNCHING;
                }
                break;

            case LAUNCHING:
                // Run launcher with custom PIDF, intake, and spindexer
                double launchPower = pidfController.calculate(LauncherTuneConfig.TARGET_VELOCITY, currentVelocity);
                launcherEx.setPower(launchPower);
                intakeTest.setAllIntake(1);
                spindexer.setPower(1);

                telemetry.addData("Launcher Status", "LAUNCHING!");

                // Return to IDLE when X is released or stopped
                if (input.x.up()) {
                    launcherEx.setPower(0);
                    intakeTest.setAllIntake(0);
                    spindexer.setPower(0);
                    pidfController.reset();
                    launchState = LaunchState.IDLE;
                }
                break;
        }

        telemetry.addData("Launch State", launchState);
        telemetry.addData("Target Velocity", LauncherTuneConfig.TARGET_VELOCITY);
        telemetry.addData("Actual Velocity", currentVelocity);
        telemetry.update();
    }
}
