package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Intake;

/** DO THIS WITH A LOW BATTERY **/
@TeleOp(name = "Jamming Condition")
public class JammingCondition extends OpMode {
    private Intake intake;
    private double maxAmps = 0;
    private double minSpeed = 0;

    @Override
    public void init() {
        telemetry = FtcDashboard.getInstance().getTelemetry();
        intake = new Intake(hardwareMap);
    }

    @Override
    public void loop() {
        intake.intakeOn(gamepad1.a, false);   // hold A to run

        double amps = intake.getAmps();
        maxAmps = Math.max(maxAmps, amps);

        telemetry.addData("amps", amps);
        telemetry.addData("speed", Math.abs(intake.getSpeed()));
        telemetry.addData("max amps", maxAmps);
        telemetry.update();
    }
}