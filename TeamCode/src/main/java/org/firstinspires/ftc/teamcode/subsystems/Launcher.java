package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Launcher {

    private static final double POWER = 0.65;

    private final DcMotor launchTop;
    private final DcMotor launchBottom;

    public Launcher(HardwareMap hardwareMap) {
        launchTop = hardwareMap.get(DcMotor.class, "launchTop");
        launchBottom = hardwareMap.get(DcMotor.class, "launchBottom");
        launchTop.setDirection(DcMotorSimple.Direction.FORWARD);
        launchBottom.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void setLauncher(boolean on) {
        double power = on ? POWER : 0;
        launchTop.setPower(power);
        launchBottom.setPower(power);
    }
}