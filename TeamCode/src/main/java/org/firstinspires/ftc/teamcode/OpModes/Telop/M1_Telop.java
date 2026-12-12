package org.firstinspires.ftc.teamcode.OpModes.Telop;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.intakeFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftRear;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightRear;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.spindexer;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.counterRoller;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.aProccedural.Components;
import org.firstinspires.ftc.teamcode.aProccedural.Input;

@TeleOp(name = "M1_Telop")
public class M1_Telop extends OpMode {

    enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCHING
    }
    private LaunchState launchState;

    // Variables
    private Input input;

    // Launcher / Spindexer
    private double adjustSpeed = 1500; // Target velocity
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
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launchState = LaunchState.IDLE;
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
        }
        if (input.left_trigger.up()) {
            intakeTest.setAllIntake(0);
        }

        // Right Trigger: Intake + Spindexer
        if (input.right_trigger.down() && !intakeReverse) {
            intakeTest.setAllIntake(1);
            spindexer.setPower(0.5);
        } else if (input.right_trigger.down() && intakeReverse) {
            intakeTest.setAllIntake(-1);
            spindexer.setPower(-0.5);
        }
        if (input.right_trigger.up()) {
            intakeTest.setAllIntake(0);
            spindexer.setPower(0);
        }

        // Adjust speed with bumpers
        if (input.left_bumper.down()) {
            adjustSpeed -= adjustIncrement;
        }
        if (input.right_bumper.down()) {
            adjustSpeed += adjustIncrement;
        }

        // --- LAUNCHER STATE MACHINE ---
        switch (launchState) {
            case IDLE:
                // Run launcher at low speed
                launcher.setVelocity(lowSpeed);

                // Press X to start spinning up for launch
                if (input.square.down()) {
                    launchState = LaunchState.SPIN_UP;
                }
                break;

            case SPIN_UP:
                // Spin up launcher to target speed
                launcher.setVelocity(adjustSpeed);

                telemetry.addData("Launcher Status", "Spinning up... Current: %.1f / Target: %.1f", launcher.getVelocity(), adjustSpeed);

                // Do NOT move to LAUNCHING until up to speed (e.g., within 95% of target velocity)
                if (Math.abs(launcher.getVelocity()) >= Math.abs(adjustSpeed) * 0.95) {
                    launchState = LaunchState.LAUNCHING;
                }
                break;

            case LAUNCHING:
                // Run launcher, intake, and spindexer together
                launcher.setVelocity(adjustSpeed);
                intakeTest.setAllIntake(1);
                spindexer.setPower(1);

                telemetry.addData("Launcher Status", "LAUNCHING!");

                // Return to IDLE when X is released or stopped
                if (input.square.up()) {
                    launcher.setVelocity(0);
                    intakeTest.setAllIntake(0);
                    spindexer.setPower(0);
                    launchState = LaunchState.IDLE;
                }
                break;
        }

        telemetry.addData("Launch State", launchState);
        telemetry.update();
    }
}