package org.firstinspires.ftc.teamcode.aProccedural;

import static org.firstinspires.ftc.teamcode.aProccedural.Constants.reset_Motors;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class Components {
            public static DcMotor leftFront;
            public static DcMotorEx rightFront;
            public static DcMotorEx leftBack;
            public static DcMotorEx rightBack;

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
                leftFront = hardwareMap.get(DcMotorEx.class, "frontleft");
                rightFront = hardwareMap.get(DcMotorEx.class, "frontright");
                leftBack = hardwareMap.get(DcMotorEx.class, "backleft");
                rightBack = hardwareMap.get(DcMotorEx.class, "backright");

                leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


                leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                leftBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                rightBack.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

                leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
                rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
                leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
                rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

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
                //leftFeedRoller = hardwareMap.get(CRServo.class, "leftRoller");
                //rightFeedRoller = hardwareMap.get(CRServo.class, "rightRoller");
                //kicker = hardwareMap.get(Servo.class, "kicker");

                //leftFeedRoller.setDirection(DcMotorSimple.Direction.REVERSE);

                // Initialize counter roller
                counterRoller = hardwareMap.get(CRServo.class, "counterRoller");
                counterRoller.setDirection(DcMotorSimple.Direction.FORWARD);

                intakeLift = hardwareMap.get(Servo.class, "intakeLift");
                depollenatorLeft = hardwareMap.get(Servo.class, "depollenatorLeft");
                depollenatorRight = hardwareMap.get(Servo.class, "depollenatorRight");
            }

            public static void initComponents(HardwareMap hardwareMap, boolean resetMotors) {
                initComponents(hardwareMap);
                if (resetMotors) reset_Motors();
            }

        }
