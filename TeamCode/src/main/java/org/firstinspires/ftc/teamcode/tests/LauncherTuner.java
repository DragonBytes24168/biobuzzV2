package org.firstinspires.ftc.teamcode.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;

@Config
@TeleOp(name = "LauncherTuner")
public class LauncherTuner extends OpMode {
    public static double target = 1340;
    boolean launchToggle = false;
    ElapsedTime shotTimer = new ElapsedTime();
    boolean shooting = false;
    Launcher launcher;
    Intake intake;
    Gate gate;
    boolean intakeToggle = false;

    public void init() {
        intake = new Intake(hardwareMap);
        launcher = new Launcher(hardwareMap);
        gate = new Gate(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }
    public void loop() {
        //INTAKE
        if (gamepad1.dpadDownWasPressed())
            intakeToggle = !intakeToggle;

        //OUTTAKE (hold left bumper), otherwise intake
        if (gamepad1.left_bumper) {
            intake.outtakeOn(true);
        } else {
            intake.intakeOn(intakeToggle, false);
        }

        //GATE
        if (gamepad2.right_trigger_pressed){
            shooting = true;
            shotTimer.reset();
        }
        if (shotTimer.seconds() > 1.5) shooting = false;
        gate.open(shooting);

        if (gamepad1.dpadUpWasPressed())
            launchToggle = !launchToggle;
        launcher.setTargetVelocity(target);
        launcher.setOn(launchToggle);
        launcher.update();

        telemetry.addData("target", target);
        telemetry.addData("velocity", launcher.getVelocity());
        telemetry.update();
    }
    public void stop() {
        launcher.stop();
    }
}