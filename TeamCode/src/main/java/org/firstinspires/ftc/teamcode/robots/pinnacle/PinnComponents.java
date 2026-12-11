package org.firstinspires.ftc.teamcode.robots.pinnacle;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Pinnacle's hardware. The drive motors use the same config names as every robot (MecanumDrive needs them);
 * the intake, spindexer, launcher and counter roller keep Pinnacle's own names. Only Pinnacle code uses this class.
 */
public class PinnComponents {
    public static DcMotor frontLeft;
    public static DcMotor frontRight;
    public static DcMotor backLeft;
    public static DcMotor backRight;
    public static DcMotor intakeFront;
    public static DcMotor intakeRear;
    public static DcMotor spindexer;
    public static DcMotorEx launcher;
    public static Servo flowerFront;
    public static Servo shootingServo;
    public static CRServo counterRoller;

    public static void initComponents(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, "frontleft");
        frontRight = hardwareMap.get(DcMotor.class, "frontright");
        backLeft = hardwareMap.get(DcMotor.class, "backleft");
        backRight = hardwareMap.get(DcMotor.class, "backright");

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // same as Pinnacle.java: left side reversed, so positive power on every wheel drives forward
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeFront= hardwareMap.get(DcMotor.class,"intakefront");
        intakeFront.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        spindexer = hardwareMap.get(DcMotor.class,"spindexer");
        spindexer.setDirection(DcMotorSimple.Direction.REVERSE);
        spindexer.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher = hardwareMap.get(DcMotorEx.class,"launcher");
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        counterRoller = hardwareMap.get(CRServo.class, "counterroller");
        counterRoller.setDirection(CRServo.Direction.REVERSE);

    }
}
