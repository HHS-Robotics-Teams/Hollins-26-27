package org.firstinspires.ftc.teamcode.aProccedural;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.turret;
import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

public class Constants {
    // Roadrunner Saved Auto End Pose for TeleOp Seamless Alignment
    public static Pose2d autoEndPose = new Pose2d(-62, 14, Math.toRadians(0));

    public static double launcher_Idle_Velocity = 500;
    public static double launcher_Launching_Velocity = 1500;
    public static double launch_Threshold = 50;

    // AprilTag Distance-Based Launch Velocities (Short, Mid, Far)
    public static double launcher_Short_Velocity = 1300.0;
    public static double launcher_Mid_Velocity = 1500.0;
    public static double launcher_Far_Velocity = 1700.0;
    public static double short_Distance_Threshold = 35.0; // inches
    public static double far_Distance_Threshold = 60.0;   // inches

    /**
     * Calculates recommended launcher velocity based on target distance in inches.
     */
    public static double calculateVelocityFromDistance(double distanceInches) {
        if (distanceInches <= 0) {
            return launcher_Launching_Velocity;
        } else if (distanceInches <= short_Distance_Threshold) {
            return launcher_Short_Velocity;
        } else if (distanceInches >= far_Distance_Threshold) {
            return launcher_Far_Velocity;
        } else {
            double ratio = (distanceInches - short_Distance_Threshold) / (far_Distance_Threshold - short_Distance_Threshold);
            return launcher_Short_Velocity + ratio * (launcher_Far_Velocity - launcher_Short_Velocity);
        }
    }

    // Launcher Custom PIDF Coefficients
    public static double launcher_kP = 0.002000; // Do not change 0.0008
    public static double launcher_kI = 0.000000; // Do not change 0.0001
    public static double launcher_kD = 0.000050; // Do not change 0.000080
    public static double launcher_kF = 0.000425; // Do not change 0.000420

    public static double turret_Power = 1;
    public static double intake_Power = 0.75;
    public static int feed_Roller_Power = 1;

    // Positions
    public static int turret_Min_Pos = 0;
    public static int turret_Auto_Garden = 10;
    public static int turret_Auto_Flower = -10;
    public static int turret_Four_Plus_Eight_Tip_Two = 1300;

    public static int turret_Left_Pos = -690;
    public static int turret_Right_Pos = 690;
    public static int turret_Forward_Pos = 0;
    public static int turret_Backwards_Pos = 1400;
    public static int turret_Max_Left_Pos = -1300;
    public static int turret_Max_Right_Pos = 1400;
    public static double intake_low = 0.410;
    public static double intake_high = 0.750;

    public static double depollenatorleft_low = 0.1;
    public static double depollenatorleft_high = 0.890;
    public static double depollenatorright_low = 0.1;
    public static double depollenatorright_high = 0.890;


    //Flags
    public static boolean LAUNCHING = false;
    public static boolean INTAKE_REVERSED = false;
    public static boolean INTAKE_RUN = false;
    public static boolean INTAKE_FEED_ROLLERS = false;
    public static boolean intakeLiftUp = true;
    public static boolean depollenatorExtended = false;
    public static boolean autoRan = false;
    public static boolean redAuto = false;
    public static boolean blueAuto = false;

    // Alliance Hive Targets for Turret Alignment
    public static com.acmerobotics.roadrunner.Vector2d redHiveTarget = new com.acmerobotics.roadrunner.Vector2d(11, -13);
    public static com.acmerobotics.roadrunner.Vector2d blueHiveTarget = new com.acmerobotics.roadrunner.Vector2d(-11, 13);
    public static com.acmerobotics.roadrunner.Vector2d defaultHiveTarget = new com.acmerobotics.roadrunner.Vector2d(0, 0);
    public static double LaunchingPower;
    public static double CounterRollerPower;

    public static double DePollenator_time = 1.72;
    public static double IntakeMove_time = 1.00;

    // Volley Launch Sequence Timings (seconds)
    public static double volley1_Duration = 0.750;
    public static double volley_Pause_Duration = 0.05;
    public static double volley2_Duration = 0.750;

    public static ElapsedTime spinUpTime = new ElapsedTime();

    public static void reset_Motors() {
        if (!autoRan){
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(turret_Min_Pos);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public static void apply_Powers() {
        turret.setPower(turret_Power);
        launcher.setVelocity(launcher_Idle_Velocity);
    }
    public static void auto_init(){
        autoRan = false;
        redAuto = false;
        blueAuto = false;
    }
    public static void red_Auto_Ran() {
        autoRan = true;
        redAuto = true;
    }
    public static void blue_Auto_Ran() {
        autoRan = true;
        blueAuto = true;
    }

}
