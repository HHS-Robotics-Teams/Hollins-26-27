package org.firstinspires.ftc.teamcode.robots.pinnacle.opmodes;

import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backLeft;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.frontRight;
import static org.firstinspires.ftc.teamcode.robots.pinnacle.PinnComponents.backRight;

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
        // backward (positive is forward): the same way M1_Auto moved before the drive directions were standardized
        frontLeft.setPower(-0.75);
        backLeft.setPower(-0.75);
        frontRight.setPower(-0.75);
        backRight.setPower(-0.75);
        timeAtStart = getRuntime();
    }
    public void loop(){
        if (getRuntime() > (timeAtStart + .5)){
            frontLeft.setPower(0);
            backLeft.setPower(0);
            frontRight.setPower(0);
            backRight.setPower(0);
        }
    }
}
