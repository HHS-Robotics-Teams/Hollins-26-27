package org.firstinspires.ftc.teamcode.aProccedural;

import static org.firstinspires.ftc.teamcode.aProccedural.Example.ComponentsTwo.leftBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Example.ComponentsTwo.leftFront;
import static org.firstinspires.ftc.teamcode.aProccedural.Example.ComponentsTwo.rightBack;
import static org.firstinspires.ftc.teamcode.aProccedural.Example.ComponentsTwo.rightFront;
import static java.lang.Math.abs;
import static java.lang.Math.max;

public class TeleOpDrive {

    @SuppressWarnings("ReassignedVariable")
    public static void run(double forward, double strafes, double rotates){
        //thresholds
        if (abs(forward) <= 0.15) {
            forward = 0;
        }
        if (abs(strafes) <= 0.15) {
            strafes = 0;
        }
        if (abs(rotates) <= 0.15) {
            rotates = 0;
        }

        //Power fixer
        double denominator = max((abs(forward) + abs(strafes) + abs(rotates)), 1.75);

        //Setting Powers
        leftFront.setPower((forward + strafes + rotates) / denominator);
        rightFront.setPower((forward - strafes - rotates) / denominator);
        leftBack.setPower((forward - strafes + rotates) / denominator);
        rightBack.setPower((forward + strafes - rotates) / denominator);
    }

}
