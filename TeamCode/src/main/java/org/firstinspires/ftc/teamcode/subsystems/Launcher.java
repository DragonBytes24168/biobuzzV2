package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Launcher {

    private static final double POWER = 0.65;

    private final DcMotor launchTop;
    private final DcMotor launchBottom;

    /** Initializes the original launcher motors and directions, stops them, and selects open-loop power control. */
    public Launcher(HardwareMap hardwareMap) {
        launchTop = hardwareMap.get(DcMotor.class, "launchTop");
        launchBottom = hardwareMap.get(DcMotor.class, "launchBottom");
        launchTop.setDirection(DcMotorSimple.Direction.FORWARD);
        launchBottom.setDirection(DcMotorSimple.Direction.REVERSE);
        // The PIDF test may have left these devices in RUN_USING_ENCODER.
        // Explicitly restore power control when selecting the original launcher.
        stop();
        launchTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        launchBottom.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Runs both launcher motors at the fixed POWER setting when true, or sets both to zero when false. */
    public void setLauncher(boolean on) {
        double power = on ? POWER : 0;
        launchTop.setPower(power);
        launchBottom.setPower(power);
    }
    /** Stops both launcher motors, attempting the second motor even if stopping the first throws an exception. */
    public void stop() {
        try {
            launchTop.setPower(0);
        } finally {
            launchBottom.setPower(0);
        }
    }
}
