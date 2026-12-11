package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.leftFront;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.leftRear;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.rightFront;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.rightRear;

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
        double y= gamepad1.left_stick_y;
        double x= -gamepad1.left_stick_x;
        double rx= -gamepad1.right_stick_x;

        leftFront.setPower(y+x+rx);
        leftRear.setPower(y-x+rx);
        rightFront.setPower(y-x-rx);
        rightRear.setPower(y+x-rx);

    }
}
