package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightFront;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.aProccedural.Components;

/**
 * Simple Mecanum Motor Direction Debugger.
 * Press buttons to spin individual drive motors at low power (0.25).
 */
@TeleOp(name = "Mecanum Direction Debugger", group = "Testing")
public class mecaumdirectiondebuger extends OpMode {


    private final double TEST_POWER = 0.25; // Low test power

    @Override
    public void init() {
        Components.initComponents(hardwareMap);
    }

    @Override
    public void loop() {
        // Press button / D-Pad to turn on individual motor at low power (0.25)
        leftFront.setPower((gamepad1.x || gamepad1.dpad_up) ? TEST_POWER : 0);
        leftBack.setPower((gamepad1.y || gamepad1.dpad_down) ? TEST_POWER : 0);
        rightFront.setPower((gamepad1.b || gamepad1.dpad_right) ? TEST_POWER : 0);
        rightBack.setPower((gamepad1.a || gamepad1.dpad_left) ? TEST_POWER : 0);

        // Right Trigger: Test ALL 4 motors forward together at low power
        if (gamepad1.right_trigger > 0.1) {
            leftFront.setPower(TEST_POWER);
            leftBack.setPower(TEST_POWER);
            rightFront.setPower(TEST_POWER);
            rightBack.setPower(TEST_POWER);
        }

        // Live telemetry output
        telemetry.addData("X / D-Pad Up", "Front Left  (\"leftFront\")  Power: %.2f | Enc: %d", leftFront.getPower(), leftFront.getCurrentPosition());
        telemetry.addData("Y / D-Pad Down", "Back Left   (\"leftBack\")   Power: %.2f | Enc: %d", leftBack.getPower(), leftBack.getCurrentPosition());
        telemetry.addData("B / D-Pad Right", "Front Right (\"frontright\") Power: %.2f | Enc: %d", rightFront.getPower(), rightFront.getCurrentPosition());
        telemetry.addData("A / D-Pad Left", "Back Right  (\"backright\")  Power: %.2f | Enc: %d", rightBack.getPower(), rightBack.getCurrentPosition());
        telemetry.addData("Right Trigger", "Test ALL 4 Motors Forward @ 0.25 Power");
        telemetry.update();
    }
}
