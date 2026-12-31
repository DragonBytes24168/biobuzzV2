package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Turret;

@Config
@TeleOp(name = "TurretTuner")
public class TurretTuner extends OpMode {
    public static double target;
    Turret turret;

    public void init(){
        turret = new Turret(hardwareMap);
        telemetry = FtcDashboard.getInstance().getTelemetry();
    }
    public void loop(){
        turret.goTo(target);
        telemetry.addData("target", target);
        telemetry.addData("angle", turret.getAngle());
        telemetry.addData("time", getRuntime());
        telemetry.update();
    }
}