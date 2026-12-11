package org.firstinspires.ftc.teamcode.aProccedural;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Components {
    public static DcMotor frontLeft;
    public static DcMotor frontRight;
    public static DcMotor backLeft;
    public static DcMotor backRight;
    public static DcMotor turret;

    public static DcMotorEx launcher;
    public static DcMotor intakeFront;
    public static DcMotor conveyor;
    //public static CRServo leftFeedRoller;
    //public static CRServo rightFeedRoller;
    //public static Servo kicker;
    public static CRServo counterRoller;
    public static Servo intakeLift;
    public static Servo depollenatorLeft;
    public static Servo depollenatorRight;

    public static void initComponents(HardwareMap hardwareMap) {
        //Initialize Drive Motors
        frontLeft = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft = hardwareMap.get(DcMotor.class, "backleft");
        backRight = hardwareMap.get(DcMotor.class, "backright");

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        //Initialize Turret motor
        turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setDirection(DcMotorSimple.Direction.REVERSE);

        // Initialize Launcher motor
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);

        // Initialize intake motor
        intakeFront = hardwareMap.get(DcMotor.class, "intakeFront");
        intakeFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeFront.setDirection(DcMotorSimple.Direction.FORWARD);

        // Initialize Feed Rollers
        conveyor = hardwareMap.get(DcMotor.class, "conveyor");
        conveyor.setDirection(DcMotorSimple.Direction.FORWARD);

        // Initialize counter roller
        counterRoller = hardwareMap.get(CRServo.class, "counterRoller");
        counterRoller.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeLift = hardwareMap.get(Servo.class, "intakeLift");
        depollenatorLeft = hardwareMap.get(Servo.class, "depollenatorLeft");
        depollenatorRight = hardwareMap.get(Servo.class, "depollenatorRight");
    }

    /**
     * Operates both depollenator servos to either extended (high) or retracted (low) positions.
     */
    public static void operateDepollenator(boolean extended) {
        Constants.depollenatorExtended = extended;
        if (depollenatorLeft != null) {
            depollenatorLeft.setPosition(extended ? Constants.depollenatorleft_low : Constants.depollenatorleft_high);
        }
        if (depollenatorRight != null) {
            depollenatorRight.setPosition(extended ? Constants.depollenatorright_low : Constants.depollenatorright_high);
        }
    }

    /**
     * Toggles depollenator servos between extended and retracted states.
     */
    public static void toggleDepollenator() {
        operateDepollenator(!Constants.depollenatorExtended);
    }

    /**
     * Operates the intake lift servo to either raised (high) or lowered (low) positions.
     */
    public static void operateIntakeLift(boolean up) {
        Constants.intakeLiftUp = up;
        if (intakeLift != null) {
            intakeLift.setPosition(up ? Constants.intake_high : Constants.intake_low);
        }
    }

    /**
     * Toggles the intake lift servo between raised and lowered states.
     */
    public static void toggleIntakeLift() {
        operateIntakeLift(!Constants.intakeLiftUp);
    }
}
