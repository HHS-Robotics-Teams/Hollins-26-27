package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.leftFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.rightFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.aProccedural.Components;

@Autonomous
public class MoveAuto extends OpMode {
    double timeAtStart;
    @Override
    public void init() {
        Components.initComponents(hardwareMap);
        reset_Motors();

    }
    @Override
    public void start(){
        leftFront.setPower(.75);
        rightFront.setPower(.75);
        leftBack.setPower(.75);
        rightBack.setPower(.75);
        timeAtStart = getRuntime();
    }

    @Override
    public void loop() {
        if (getRuntime() > (timeAtStart + .5)) {
            leftFront.setPower(0);
            rightFront.setPower(0);
            leftBack.setPower(0);
            rightBack.setPower(0);

        }
    }
}
