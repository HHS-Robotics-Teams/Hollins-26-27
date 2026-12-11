package org.firstinspires.ftc.teamcode.robots.pinnacle;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.field.RouteTuning;
import org.firstinspires.ftc.teamcode.robots.Robot;

/**
 * Pinnacle (27519): goBILDA Pinpoint with 2 odometry pods (added 2026-12-11). Not tuned yet.
 * Robot config name on the Control Hub: "pinnacle" (or "pinnacle-anything").
 */
@Config
public final class Pinnacle {
    public static final String CONFIG_NAME = "pinnacle";
    public static final String TAG = "pinn";

    public static MecanumDrive.Params PARAMS = new MecanumDrive.Params();

    // route geometry (shared with MeepMeep in PinnRoute); tune live in Dashboard under Pinnacle.ROUTE
    public static RouteTuning ROUTE = PinnRoute.TUNING;

    static {
        PARAMS.usePinpoint = true;

        // left side reversed, as in PinnComponents; confirm with MecanumMotorDirectionDebugger
        PARAMS.reversefrontLeft = true;
        PARAMS.reversebackLeft = true;
        PARAMS.reversefrontRight = false;
        PARAMS.reversebackRight = false;
        PARAMS.reverseLeftFront = true;
        PARAMS.reverseLeftBack = true;
        PARAMS.reverseRightFront = false;
        PARAMS.reverseRightBack = false;

        PARAMS.logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
        PARAMS.usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD;

        // TODO: tune (see the Robot Configs doc for the order); record results here.
        // Every value is set here on purpose: the defaults in MecanumDrive.Params are nerdvana's.
        // With kS and kV at 0, Road Runner routes do not move the robot.
        PARAMS.inPerTick = 0.00198; // starting value for goBILDA 4-bar pods; swingarm pods 0.00297. Measure with ForwardPushTest
        PARAMS.lateralInPerTick = PARAMS.inPerTick;
        PARAMS.trackWidthTicks = 0;

        PARAMS.pinpointParYTicks = 0.0; // from AngularRampLogger
        PARAMS.pinpointPerpXTicks = 0.0; // from AngularRampLogger
        PARAMS.reversePinpointPar = false; // DeadWheelDirectionDebugger
        PARAMS.reversePinpointPerp = false; // DeadWheelDirectionDebugger

        PARAMS.kS = 0;
        PARAMS.kV = 0;
        PARAMS.kA = 0;

        PARAMS.axialGain = 0.0;
        PARAMS.lateralGain = 0.0;
        PARAMS.headingGain = 0.0;

        PARAMS.axialVelGain = 0.0;
        PARAMS.lateralVelGain = 0.0;
        PARAMS.headingVelGain = 0.0;
    }

    public static final Robot ROBOT = new Robot(CONFIG_NAME, TAG, PARAMS, ROUTE, PinnMechanisms::new, PinnAutos.APPROVED);

    private Pinnacle() {}
}
