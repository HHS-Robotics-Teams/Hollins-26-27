package org.firstinspires.ftc.teamcode.robots.pinnacle;

import org.firstinspires.ftc.teamcode.field.RouteTuning;

/** Pinnacle's shape and mechanisms as routes see them. Shared with MeepMeep: no hardware imports here. */
public final class PinnRoute {
    public static final RouteTuning TUNING = new RouteTuning();

    static {
        // TODO: measure Pinnacle; these are theCube's numbers
        TUNING.length = 18;
        TUNING.width = 18;
        TUNING.intakeSides = new double[] {0}; // intakefront
        TUNING.intakeReach = 9;
        TUNING.launchDistance = 30;
        TUNING.launchFacing = 0; // TODO: which way the fixed turret points, degrees from the robot's front
        TUNING.launchArc = 0;    // turret fixed for now; when it turns, at most 170 each way
    }

    private PinnRoute() {}
}
