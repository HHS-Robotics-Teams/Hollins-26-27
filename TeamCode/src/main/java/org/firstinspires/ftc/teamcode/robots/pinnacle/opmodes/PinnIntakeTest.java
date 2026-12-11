package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.intakeFront;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents;
import org.firstinspires.ftc.teamcode.aProccedural.Input;

@TeleOp(name = "Pinnacle Intake Test", group = "Pinnacle")
public class PinnIntakeTest extends OpMode {

    // Variables
    // Setup
    private Input input;

    // Intake
    private Boolean intakeReverse;
    private Boolean INTAKE_RUN;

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

        // Intake
        intakeReverse = input.a.held();
        telemetry.addData("Intake Direction", intakeReverse ? "Reverse" : "Forward");

        // Logic
        if(input.left_trigger.down() && !intakeReverse) {
            setAllIntake(1);
        }
        else if(input.left_trigger.down() && intakeReverse){
            setAllIntake(-1);
        }
        if(input.left_trigger.up()){
            setAllIntake(0);
            telemetry.addData("Intake", "Off");
        }

        // Telemetry
        if(input.left_trigger.down()){
            telemetry.addData("Intake", intakeReverse ? "Reverse" : "Forward");
        }
        telemetry.addData("Intake Power",intakeFront.getPower());
        telemetry.addData("intake Running", INTAKE_RUN);

        // Output
        telemetry.update();
    }

    // Intake
    public static void setAllIntake(int speed){
        intakeFront.setPower(speed);
    }
}
