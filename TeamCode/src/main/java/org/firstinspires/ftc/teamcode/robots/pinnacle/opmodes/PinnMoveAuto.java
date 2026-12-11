package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.leftFront;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.leftRear;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.rightFront;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.rightRear;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents;

@Autonomous(name = "Pinnacle Move Auto", group = "Pinnacle")
public class PinnMoveAuto extends OpMode {
    double timeAtStart;

    public void init() {
        PinnComponents.initComponents(hardwareMap);
    }

    public void start(){
        //PinnSpindexerTest.spinTheDexerLikeCrazy();
        leftFront.setPower(0.75);
        leftRear.setPower(0.75);
        rightFront.setPower(0.75);
        rightRear.setPower(0.75);
        timeAtStart = getRuntime();
    }
    public void loop(){
        if (getRuntime() > (timeAtStart + .5)){
            leftFront.setPower(0);
            leftRear.setPower(0);
            rightFront.setPower(0);
            rightRear.setPower(0);
        }
    }
}
