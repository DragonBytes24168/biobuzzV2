package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Config
public class Launcher {
    DcMotorEx top, bottom;
    VoltageSensor battery;
    double targetVelocity = 1380; // ticks/s
    boolean on = false;
    public static double bangRange = 80;
    public static double kP = 0.0005;
    public static double kS = 0.08;
    public static double kV = 0.000395;



    public Launcher(HardwareMap hardwareMap) {
        top = hardwareMap.get(DcMotorEx.class, "launchTop");
        bottom = hardwareMap.get(DcMotorEx.class, "launchBottom");
        battery = hardwareMap.voltageSensor.iterator().next();
        top.setDirection(DcMotorSimple.Direction.FORWARD);
        bottom.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx m : new DcMotorEx[]{top, bottom}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }
    public void setTargetVelocity(double velocity) { targetVelocity = velocity; }
    public void setOn(boolean enabled) { on = enabled; }

    public void update() {
        double power = 0;
        if (on) {
            double error = targetVelocity - getVelocity();
            if (error > bangRange) power = 1;
            else power = (kS + kV * targetVelocity) * 12.0 / battery.getVoltage()
                    + kP * error;
        }
        power = Math.max(0, Math.min(1, power));
        top.setPower(power);
        bottom.setPower(power);
    }
    public double getVelocity() {
        return (top.getVelocity() + bottom.getVelocity()) / 2;
    }
    public boolean isReady() {
        return on && Math.abs(getVelocity() - targetVelocity) < 0.05 * targetVelocity;
    }
    public void stop() {
        on = false;
        top.setPower(0);
        bottom.setPower(0);
    }
}