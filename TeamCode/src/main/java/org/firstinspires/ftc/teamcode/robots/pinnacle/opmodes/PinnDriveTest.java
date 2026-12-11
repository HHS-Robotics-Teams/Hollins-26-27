package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontRight;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backRight;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents;
import org.firstinspires.ftc.teamcode.aProccedural.Input;

@TeleOp(name = "Pinnacle Drive Test", group = "Pinnacle")
public class PinnDriveTest extends OpMode {

    // Variables
    // Setup
    private Input input;

    @Override
    public void init() {
        // Setup
        PinnComponents.initComponents(hardwareMap);
        input = new Input();
    }

    @Override
    public void loop() {
        // Setup
        input.pollGamepad(gamepad1);

        // Drivetrain
        double y = -gamepad1.left_stick_y; // forward is positive
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        frontLeft.setPower(y+x+rx);
        backLeft.setPower(y-x+rx);
        frontRight.setPower(y-x-rx);
        backRight.setPower(y+x-rx);

    }
}
