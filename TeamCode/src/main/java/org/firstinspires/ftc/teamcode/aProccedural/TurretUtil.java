package org.firstinspires.ftc.teamcode.aProccedural;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.turret;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Backwards_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Forward_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Left_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Max_Pos;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Power;
import static org.firstinspires.ftc.teamcode.aProccedural.Constants.turret_Right_Pos;

import com.qualcomm.robotcore.hardware.DcMotor;

public class TurretUtil {

    // flag for debugging stuff
    private boolean debug = false;

    // --- runToLaunch Vars ---
    private int RANGE_THRESHOLD = 25;
    private int TURRET_SLOWDOWN_THRESHOLD = 70; //margin in ticks

    private doubel TURRET_SLOWDOWN_FACTOR = 4;
    private double NEAR_MARGIN = 3; //margin in angle units
    private double FAR_MARGIN = NEAR_MARGIN * 0.75;
    private double ANGLE_FROM_CAMERA = 0;
    private double BASE_POWER = 0.8;


    public void init() {

    }

    public void init(boolean debug) {
        this.debug = debug;
        init();
    }


    /**
     * runs turret to align to apriltag
     * @return boolean of if in launch range
     */
    public boolean runToLaunch() {
        if (debug) return true;
        if (!aprilTagMethod.isTagVisible()) return false;

        angleFromTag = aprilTagMethod.getTagBearing();
        double range = aprilTagMethod.getTagDistance();
        double margin = (range >= RANGE_THRESHOLD) ? FAR_MARGIN : NEAR_MARGIN;

        turret.setPower(moveTurret(range, margin));
        return abs(angleFromTag - ANGLE_FROM_CAMERA) <= margin;
    }

    private double moveTurret(double range, double margin) {
        power = BASE_POWER;
        delta = abs(angleFromTag - ANGLE_FROM_CAMERA);

        if (delta <= margin) return 0;

        if (delta <= TURRET_SLOWDOWN_THRESHOLD) power = calculatePower();
        return (angleFromTag > ANGLE_FROM_CAMERA) ? power : -1 * power;
    }

    // TODO pid it if you want
    private double calculatePower(double delta) {
        return delta *= delta / TURRET_SLOWDOWN_FACTOR;
    }

}
