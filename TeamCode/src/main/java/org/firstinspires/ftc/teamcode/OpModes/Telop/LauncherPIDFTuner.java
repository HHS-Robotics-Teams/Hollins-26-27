package org.firstinspires.ftc.teamcode.OpModes.Telop;

import static org.firstinspires.ftc.teamcode.aProccedural.Components.launcher;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.aProccedural.Components;

@TeleOp(name = "Launcher PIDF Tuner", group = "Tuning")
public class LauncherPIDFTuner extends OpMode {

    private DcMotorEx launcherEx;
    private MultipleTelemetry dashboardTelemetry;
    private PIDFCoefficients lastPidf = null;

    @Override
    public void init() {
        Components.initComponents(hardwareMap);

        dashboardTelemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        launcherEx = (DcMotorEx) launcher;
        launcherEx.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        dashboardTelemetry.addData("Status", "Initialized. Adjust P, I, D, F and TARGET_VELOCITY in FTC Dashboard.");
        dashboardTelemetry.update();
    }

    @Override
    public void loop() {
        // Fetch current PIDF coefficients from FTC Dashboard Config (@Config)
        PIDFCoefficients targetPidf = new PIDFCoefficients(
            LauncherTuneConfig.P,
            LauncherTuneConfig.I,
            LauncherTuneConfig.D,
            LauncherTuneConfig.F
        );

        // Update PIDF coefficients on the motor if they changed
        if (lastPidf == null ||
            lastPidf.p != targetPidf.p ||
            lastPidf.i != targetPidf.i ||
            lastPidf.d != targetPidf.d ||
            lastPidf.f != targetPidf.f) {

            launcherEx.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, targetPidf);
            lastPidf = targetPidf;
        }

        // Run motor at target velocity when holding A
        if (gamepad1.a) {
            launcherEx.setVelocity(LauncherTuneConfig.TARGET_VELOCITY);
        } else {
            launcherEx.setVelocity(0);
        }

        // Telemetry for FTC Dashboard & Driver Station
        dashboardTelemetry.addData("Target Velocity", LauncherTuneConfig.TARGET_VELOCITY);
        dashboardTelemetry.addData("Actual Velocity", launcherEx.getVelocity());
        dashboardTelemetry.addData("Error", LauncherTuneConfig.TARGET_VELOCITY - launcherEx.getVelocity());
        dashboardTelemetry.addData("Motor Power", launcherEx.getPower());
        dashboardTelemetry.addData("P", targetPidf.p);
        dashboardTelemetry.addData("I", targetPidf.i);
        dashboardTelemetry.addData("D", targetPidf.d);
        dashboardTelemetry.addData("F", targetPidf.f);
        dashboardTelemetry.addData("Hold [A] to Run Motor", gamepad1.a ? "RUNNING" : "STOPPED");
        dashboardTelemetry.update();
    }
}
