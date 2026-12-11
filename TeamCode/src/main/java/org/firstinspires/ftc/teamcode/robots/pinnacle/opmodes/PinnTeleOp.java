package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.launcher;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontRight;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backRight;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.spindexer;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents;
import org.firstinspires.ftc.teamcode.aProccedural.Input;

@TeleOp(name = "Pinnacle TeleOp", group = "Pinnacle")
public class PinnTeleOp extends OpMode {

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
        PinnComponents.initComponents(hardwareMap);
        input = new Input();

        spindexer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launchState = LaunchState.IDLE;
    }

    @Override
    public void loop() {
        input.pollGamepad(gamepad1);

        // Drivetrain
        double y = -gamepad1.left_stick_y; // forward is positive
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        frontLeft.setPower(y + x + rx);
        backLeft.setPower(y - x + rx);
        frontRight.setPower(y - x - rx);
        backRight.setPower(y + x - rx);

        // Left Trigger: Intake only
        intakeReverse = input.a.held();
        if (input.left_trigger.down() && !intakeReverse) {
            PinnIntakeTest.setAllIntake(1);
        } else if (input.left_trigger.down() && intakeReverse) {
            PinnIntakeTest.setAllIntake(-1);
        }
        if (input.left_trigger.up()) {
            PinnIntakeTest.setAllIntake(0);
        }

        // Right Trigger: Intake + Spindexer
        if (input.right_trigger.down() && !intakeReverse) {
            PinnIntakeTest.setAllIntake(1);
            spindexer.setPower(0.5);
        } else if (input.right_trigger.down() && intakeReverse) {
            PinnIntakeTest.setAllIntake(-1);
            spindexer.setPower(-0.5);
        }
        if (input.right_trigger.up()) {
            PinnIntakeTest.setAllIntake(0);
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
                if (input.x.down()) {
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
                PinnIntakeTest.setAllIntake(1);
                spindexer.setPower(1);

                telemetry.addData("Launcher Status", "LAUNCHING!");

                // Return to IDLE when X is released or stopped
                if (input.x.up()) {
                    launcher.setVelocity(0);
                    PinnIntakeTest.setAllIntake(0);
                    spindexer.setPower(0);
                    launchState = LaunchState.IDLE;
                }
                break;
        }

        telemetry.addData("Launch State", launchState);
        telemetry.update();
    }
}
