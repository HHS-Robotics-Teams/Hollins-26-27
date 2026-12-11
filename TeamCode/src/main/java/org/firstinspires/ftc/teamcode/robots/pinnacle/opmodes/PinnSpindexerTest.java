package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.spindexer;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.launcher;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.counterRoller;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents;
import org.firstinspires.ftc.teamcode.aProccedural.Input;

@TeleOp(name = "Pinnacle Spindexer Test", group = "Pinnacle")
public class PinnSpindexerTest extends OpMode {

    // Variables
    // Setup
    private Input input;

    // Spindexer
    private static double adjustSpeed = 1400;
    private double adjustIncrement = 100;
    private double ticksPerRev = spindexer.getMotorType().getTicksPerRev();
    private int ticks90 = (int) Math.round(90/360*ticksPerRev);
    public static ElapsedTime elapsedTime = new ElapsedTime();

    @Override
    public void init() {
        // Setup
        PinnComponents.initComponents(hardwareMap);
        input = new Input();

        // Spindexer
        spindexer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        // Setup
        input.pollGamepad(gamepad1);

        // Spindexer
        if (input.left_bumper.down()) {
            adjustSpeed -= adjustIncrement;
            telemetry.addData("Adjusted DOWN to "+adjustSpeed+" by increment ",adjustIncrement);
        }
        if (input.right_bumper.down()) {
            adjustSpeed += adjustIncrement;
            telemetry.addData("Adjusted UP to "+adjustSpeed+" by increment ",adjustIncrement);
        }

        if (input.y.down()) {
            //spinTheDexer(90);
            spindexer.setPower(.15);
            //spindexer.setTargetPosition(spindexer.getCurrerntPosition()+50);
            telemetry.addData("y pressed?", input.y.down());
            telemetry.addData("motor power", spindexer.getPower());
            telemetry.update();
        }
        if (input.y.up()) {
            spindexer.setPower(0);
            telemetry.addData("y unpressed? ", input.y.up());
            telemetry.addData("motor power ", spindexer.getPower());
            telemetry.update();
        }
        if (input.x.down()) {
            spinTheDexerLikeCrazy();
            telemetry.addData("x pressed? ", input.x.down());
            telemetry.addData("motor power ", spindexer.getPower());
            telemetry.update();
        }
        if (input.x.up()) {
            spindexer.setPower(0);
            telemetry.addData("x unpressed?", input.x.up());
            telemetry.addData("motor power ", spindexer.getPower());
            telemetry.update();
        }
    }

    // Spindexer
    public void spinTheDexer(int ticks) {
        spindexer.setTargetPosition(spindexer.getCurrentPosition() + ((int) ticks));
    }

    public static void spinTheDexerLikeCrazy() {
        launcher.setVelocity(adjustSpeed);
        counterRoller.setPower(1);
        elapsedTime.reset();

        while (elapsedTime.seconds() < 1.5) {
        }
        spindexer.setPower(-1);
    }

    public void resetSpinDexer()
    {

    }
}
