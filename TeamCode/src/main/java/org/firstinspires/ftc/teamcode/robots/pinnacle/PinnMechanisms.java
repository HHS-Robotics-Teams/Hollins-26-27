package org.firstinspires.ftc.teamcode.robots.pinnacle;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.SleepAction;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.field.Mechanisms;

/**
 * Pinnacle's AUTO launch and intake. Only pauses for now, as long as MeepMeep assumes, so any route still runs.
 * TODO: run the launcher, spindexer and intake here (device names in PinnComponents).
 */
public final class PinnMechanisms implements Mechanisms {
    public PinnMechanisms(HardwareMap hardwareMap) {}

    @Override
    public Action launch(double aimDegrees) {
        return new SleepAction(PinnRoute.TUNING.simLaunchSeconds);
    }

    @Override
    public Action intake(int side) {
        return new SleepAction(PinnRoute.TUNING.simIntakeSeconds);
    }

    @Override
    public String describe() {
        return "PinnMechanisms (no-op pauses)";
    }
}
